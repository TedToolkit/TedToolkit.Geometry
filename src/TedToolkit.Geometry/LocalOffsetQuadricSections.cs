// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/reach/quadric.rs::meet and its edge-interval caller.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.RoundedVector3d;
using Quadric = TedToolkit.Geometry.OffsetSectionGeometry.Quadric;
using Jet = TedToolkit.Geometry.SurfaceCertification.GapCurveJet;

namespace TedToolkit.Geometry;

internal static class LocalOffsetQuadricSections
{
    internal static OffsetSectionGeometry.Meeting BoundEdge(BSplineCurve curve, Quadric first, Quadric second,
        double tolerance, CancellationToken cancellationToken)
    {
        var result = BoundAlong(curve, tolerance, cancellationToken, Piece);
        return new(result.Upper, Crossing: result.Crossing);

        PieceBounds? Piece(ParameterInterval range)
        {
            var t = range.Midpoint;
            if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, t, 1, out var mid) ||
                !SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, new(range.Min, range.Max), 2, out var all))
                return null;
            var normalScale = Midpoint(mid.First).MaximumMagnitude;
            if (!(normalScale > 0 && double.IsFinite(normalScale)))
                return null;
            var extent = new Interval(range.Min, range.Max) - t;
            var solver = new SectionSolve(first, second, Section.Edge(mid, normalScale), cancellationToken);
            if (!solver.TryProve(Section.Edge(all, normalScale), extent, out var bound, out var midpoint))
                return null;
            return new(bound, midpoint, true);
        }
    }

    internal static double BoundCorner(Point3d vertex, Plane3d plane, Quadric first, Quadric second,
        CancellationToken cancellationToken)
    {
        var normal = new Vector(plane.Normal);
        var point = new Vector(vertex);
        var section = new Section(point, normal, (new Vector(plane.Origin) - point).Dot(normal));
        var solver = new SectionSolve(first, second, section, cancellationToken);
        if (solver.TryProve(section, 0, out var bound, out _))
            return bound;
        throw new NotSupportedException("The quadric meeting in the corner plane could not be certified.");
    }

    internal static double BoundShift(BSplineCurve curve, Quadric support, double tolerance, CancellationToken cancellationToken) =>
        BoundAlong(curve, tolerance, cancellationToken, range => ShiftPiece(curve, support, range)).Upper;

    // A certified midpoint supplies a lower bound for the maximum over the span.
    private static PieceBounds? ShiftPiece(BSplineCurve curve, Quadric support, ParameterInterval range)
    {
        var t = range.Midpoint;
        if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, new(range.Min, range.Max), 1, out var all) ||
            !SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, t, 0, out var mid))
            return null;
        var value = support.SignedDistance(all.Position, all.First, out var rate);
        if (!value.IsFinite)
            return null;
        var at = support.SignedDistance(mid.Position, default, out _);
        if (rate.IsFinite)
            value = Intersect(value, at + rate * (new Interval(range.Min, range.Max) - t));
        return new(value.Magnitude, Quadric.Absolute(at).Low, false);
    }

    private readonly record struct PieceBounds(double Upper, double Lower, bool Crossing);

    private static PieceBounds BoundAlong(BSplineCurve curve, double tolerance, CancellationToken cancellationToken,
        Func<ParameterInterval, PieceBounds?> measure)
    {
        const int maximumPieces = 8192;
        var pending = new PriorityQueue<(ParameterInterval Range, int Depth, PieceBounds? Bounds), double>();
        var unproved = new Stack<(ParameterInterval Range, int Depth, PieceBounds? Bounds)>();
        var reached = 0d;
        var attained = 0d;
        var crossing = true;
        var seen = 0;
        foreach (var span in curve.GetBezierSpans())
            Add(new(span.DomainStart, span.DomainEnd), 0);
        while (unproved.TryPop(out var piece) || pending.TryDequeue(out piece, out _))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (range, depth, value) = piece;
            var middle = range.Midpoint;
            if ((value is null || value.Value.Upper > Math.Max(reached, attained + tolerance)) &&
                depth < 36 && seen + 2 <= maximumPieces && range.Min < middle && middle < range.Max)
            {
                Add(new(range.Min, middle), depth + 1);
                Add(new(middle, range.Max), depth + 1);
            }
            else if (value is { } accepted)
            {
                reached = Math.Max(reached, accepted.Upper);
                crossing &= accepted.Crossing;
            }
            else
                throw new NotSupportedException("The quadric meeting or shift could not be certified over the entire edge.");
        }
        return new(reached, attained, crossing);

        void Add(ParameterInterval range, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            seen++;
            var bounds = measure(range);
            if (bounds is not { } proved)
            {
                unproved.Push((range, depth, null));
                return;
            }
            attained = Math.Max(attained, proved.Lower);
            pending.Enqueue((range, depth, proved), -proved.Upper);
        }
    }

    private readonly record struct Section(Vector Point, Vector Normal, Interval Height, Vector PointRate = default, Vector NormalRate = default)
    {
        internal static Section Edge(Jet jet, double normalScale) => new(jet.Position, jet.First / normalScale, default,
            jet.First, jet.Second / normalScale);
    }

    private sealed class SectionSolve(Quadric first, Quadric second, Section mid, CancellationToken cancellationToken)
    {
        private readonly Vector _axisA = first.UnitAxis;
        private readonly Vector _axisB = second.UnitAxis;
        private readonly double _scale = ReadScale(first, second, mid);

        internal bool TryProve(Section all, Interval dt, out double upper, out double lower)
        {
            upper = lower = 0;
            Span<double> center = stackalloc double[3];
            Span<double> inverse = stackalloc double[9];
            Span<Interval> enclosure = stackalloc Interval[3];
            Span<Interval> region = stackalloc Interval[3];
            if (!KrawczykRootSolver.TryFindCenter([0, 0, 0], Linearize, center, inverse) ||
                !KrawczykRootSolver.TryCertify(center, inverse, Values, Derivatives, enclosure, region))
                return false;

            var displacement = ReadVector(enclosure);
            var a = Evaluate(first, _axisA, all, displacement);
            var b = Evaluate(second, _axisB, all, displacement);
            var normal = all.Normal;
            var determinant = a.Gradient.Cross(b.Gradient).Dot(normal);
            if (!a.ValidNappe || !b.ValidNappe || !ExcludesZero(determinant))
                return false;

            var direct = displacement.ScaledLength();
            upper = (direct * _scale).High;
            if (dt == default)
            {
                lower = (direct * _scale).Low;
                return double.IsFinite(upper);
            }
            Span<Interval> midpoint = stackalloc Interval[3];
            Span<Interval> midRegion = stackalloc Interval[3];
            if (KrawczykRootSolver.TryCertify(center, inverse, MidValues, MidDerivatives, midpoint, midRegion) &&
                KrawczykRootSolver.IsStrictlyInside(midpoint, region))
            {
                var atMiddle = ReadVector(midpoint);
                var middleLength = atMiddle.ScaledLength();
                lower = (middleLength * _scale).Low;
                // Differentiate the two implicit equations and C'·d=0 on the certified branch.
                var rate = (b.Gradient.Cross(normal) * a.Gradient.Dot(all.PointRate / _scale) +
                    normal.Cross(a.Gradient) * b.Gradient.Dot(all.PointRate / _scale) +
                    a.Gradient.Cross(b.Gradient) * all.NormalRate.Dot(displacement)) / (0 - determinant);
                var tightened = direct.Low > 0 ? middleLength + displacement.Dot(rate) / direct * dt
                    : (atMiddle + rate * dt).ScaledLength();
                if (tightened.IsFinite)
                    upper = Math.Min(upper, (tightened * _scale).High);
            }
            return double.IsFinite(upper);

            bool Values(ReadOnlySpan<Interval> point, Span<Interval> values)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var offset = ReadVector(point);
                var q = Evaluate(first, _axisA, all, offset);
                var r = Evaluate(second, _axisB, all, offset);
                var velocity = all.PointRate / _scale;
                values[0] = Intersect(q.Value, Evaluate(first, _axisA, mid, offset).Value + q.Gradient.Dot(velocity) * dt);
                values[1] = Intersect(r.Value, Evaluate(second, _axisB, mid, offset).Value + r.Gradient.Dot(velocity) * dt);
                values[2] = Intersect(PlaneValue(all, offset), PlaneValue(mid, offset) + all.NormalRate.Dot(offset) * dt);
                return true;
            }

            bool Derivatives(ReadOnlySpan<Interval> point, Span<Interval> values) => ReadDerivatives(all, point, values);
            bool MidDerivatives(ReadOnlySpan<Interval> point, Span<Interval> values) => ReadDerivatives(mid, point, values);
        }

        private bool Linearize(ReadOnlySpan<double> point, Span<double> values, Span<double> jacobian)
        {
            Span<Interval> at = [point[0], point[1], point[2]];
            Span<Interval> enclosed = stackalloc Interval[3];
            Span<Interval> derivatives = stackalloc Interval[9];
            MidValues(at, enclosed);
            ReadDerivatives(mid, at, derivatives);
            for (var i = 0; i < enclosed.Length; i++)
                values[i] = Midpoint(enclosed[i]);
            for (var i = 0; i < derivatives.Length; i++)
                jacobian[i] = Midpoint(derivatives[i]);
            return true;
        }

        private bool MidValues(ReadOnlySpan<Interval> point, Span<Interval> values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var offset = ReadVector(point);
            values[0] = Evaluate(first, _axisA, mid, offset).Value;
            values[1] = Evaluate(second, _axisB, mid, offset).Value;
            values[2] = PlaneValue(mid, offset);
            return true;
        }

        private bool ReadDerivatives(Section section, ReadOnlySpan<Interval> point, Span<Interval> values)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var offset = ReadVector(point);
            Copy(Evaluate(first, _axisA, section, offset).Gradient, values[..3]);
            Copy(Evaluate(second, _axisB, section, offset).Gradient, values[3..6]);
            Copy(section.Normal, values[6..]);
            return true;

            static void Copy(Vector vector, Span<Interval> row)
            {
                row[0] = vector.X;
                row[1] = vector.Y;
                row[2] = vector.Z;
            }
        }

        private Interval PlaneValue(Section section, Vector displacement) => section.Normal.Dot(displacement) - section.Height / _scale;

        private (Interval Value, Vector Gradient, bool ValidNappe) Evaluate(Quadric support, Vector axis, Section section, Vector displacement) =>
            support.Evaluate((section.Point - new Vector(support.Origin)) / _scale + displacement, axis, _scale);

        private static double ReadScale(Quadric first, Quadric second, Section mid)
        {
            var at = Midpoint(mid.Point);
            var size = Math.Max(Math.Max(first.Radius, second.Radius),
                Math.Max(at.OffsetFrom(first.Origin).MaximumMagnitude, at.OffsetFrom(second.Origin).MaximumMagnitude));
            return size > 0 && double.IsFinite(size) ? Math.ScaleB(1, Math.ILogB(size)) : 1;
        }
    }

    private static Vector ReadVector(ReadOnlySpan<Interval> coordinates) => new(coordinates[0], coordinates[1], coordinates[2]);
    private static Point3d Midpoint(Vector vector) => new(Midpoint(vector.X), Midpoint(vector.Y), Midpoint(vector.Z));
    private static double Midpoint(Interval interval) => double.Lerp(interval.Low, interval.High, .5);
    private static bool ExcludesZero(Interval interval) => interval.Low > 0 || interval.High < 0;

    private static Interval Intersect(Interval first, Interval second)
    {
        var low = Math.Max(first.Low, second.Low);
        var high = Math.Min(first.High, second.High);
        return low <= high ? new(low, high) : first;
    }
}
