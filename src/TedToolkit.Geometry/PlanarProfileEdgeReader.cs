// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts bounded planar_pieces and its Bernstein certificates in SolidCore's prism/read.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed partial class PlanarProfileEdgeReader(Frame3d frame, double zoneTolerance, int workBudget = 2_000_000)
{
    private const double Roundoff = 2.220446049250313e-16;
    private int _work = workBudget;

    internal PlanarProfileSegment[] Read(BrepEdge edge, bool reversed, Point3d expectedStart, Point3d expectedEnd,
        double tolerance, bool splitFreeFormSpans = true)
    {
        try
        {
            return ReadPieces(edge, reversed, expectedStart, expectedEnd, tolerance, splitFreeFormSpans, combineFullTurn: false) ??
                throw new NotSupportedException("A sheet edge could not be read as exact planar profile segments.");
        }
        catch (Exception exception) when (exception is ArithmeticException or ArgumentException)
        {
            throw new NotSupportedException("A sheet edge has an unreadable planar representation.", exception);
        }
    }

    private PlanarProfileSegment[]? ReadPieces(BrepEdge edge, bool reversed, Point3d expectedStart, Point3d expectedEnd,
        double tolerance, bool splitFreeFormSpans, bool combineFullTurn)
    {
        var domain = edge.Interval;
        var source = edge.Curve;
        if (source is null || !(domain.Length > 0 && double.IsFinite(domain.Length) && double.IsFinite(tolerance)) ||
            !(domain.Min >= source.DomainStart && domain.Max <= source.DomainEnd) || !Charge(1))
            return null;
        var (ts, te) = reversed ? (domain.Max, domain.Min) : (domain.Min, domain.Max);
        var a3 = source.Evaluate(ts);
        var b3 = source.Evaluate(te);
        if (!(a3.IsFinite && b3.IsFinite && a3.OffsetFrom(expectedStart).Length <= tolerance &&
              b3.OffsetFrom(expectedEnd).Length <= tolerance))
            return null;
        var localStart = frame.ToLocal(a3);
        var localEnd = frame.ToLocal(b3);
        var a = new Point2d(localStart.X, localStart.Y);
        var b = new Point2d(localEnd.X, localEnd.Y);
        var chordLength = a.DistanceTo(b);
        if (source is Line3d or LineSegment3d)
        {
            var error = (a3.OffsetFrom(default).Length + b3.OffsetFrom(default).Length +
                         frame.Origin.OffsetFrom(default).Length) * (Roundoff * 256);
            return error < tolerance * .1 && chordLength > tolerance &&
                Math.Abs(localStart.Z - localEnd.Z) + error <= tolerance ? [new ProfileLine(a, b)] : null;
        }

        if (ExactCurveSplineForm.Read(source, domain) is not { } form ||
            !TryReadSpans(form, reversed, localStart.Z, tolerance, out var spans, out var projectionError))
            return null;
        if (!(PointOf(spans[0][0]).DistanceTo(a) + projectionError <= tolerance &&
              PointOf(spans[^1][^1]).DistanceTo(b) + projectionError <= tolerance))
            return null;
        for (var i = 1; i < spans.Length; i++)
            if (!(PointOf(spans[i - 1][^1]).DistanceTo(PointOf(spans[i][0])) + 2 * projectionError <= tolerance))
                return null;

        if (chordLength > tolerance && spans.All(span => ProvesLine(span, a, b, tolerance, projectionError)))
        {
            // Keep a proved arc where replacing it by its chord would exceed the construction zone.
            if (spans.Any(IsRational) && OffChord([.. spans.SelectMany(span => span.Select(PointOf))]) > zoneTolerance &&
                ReadArc(source, edge.CurveLabel, ts, te, spans, a, b, tolerance, projectionError, combineFullTurn) is { } nearArc)
                return nearArc;
            return [new ProfileLine(a, b)];
        }

        return ReadArc(source, edge.CurveLabel, ts, te, spans, a, b, tolerance, projectionError, combineFullTurn) ??
               (splitFreeFormSpans || spans.Length == 1 ? ReadFreeFormSpans(spans, a, b, tolerance) : null);
    }

    private bool TryReadSpans(ExactCurveSplineForm form, bool reversed, double level, double tolerance,
        out HomogeneousPoint2d[][] spans, out double error)
    {
        spans = [];
        error = 0;
        var spline = form.Spline;
        var degree = spline.Degree;
        var count = spline.ControlPoints.Length;
        var knots = spline.Knots;
        if (degree is < 1 or > 32 || count > 4096 || knots.Length > 8192 ||
            !Charge((long)count * (knots.Length + 2) * (degree + 1)))
            return false;
        var boundaries = new List<double> { form.Domain.Min };
        foreach (var knot in knots)
            if (knot > boundaries[^1] && knot < form.Domain.Max)
                boundaries.Add(knot);
        boundaries.Add(form.Domain.Max);
        var spanCount = boundaries.Count - 1;
        if (spanCount > 256 || spanCount * (degree + 1) > 8192)
            return false;

        var originLength = frame.Origin.OffsetFrom(default).Length;
        spans = new HomogeneousPoint2d[spanCount][];
        for (var j = 0; j < spanCount; j++)
        {
            var piece = spline.Extract(new(boundaries[j], boundaries[j + 1]));
            var weights = piece.Weights;
            var weightScale = 1d;
            if (!weights.IsEmpty)
            {
                weightScale = 0;
                foreach (var weight in weights)
                    weightScale = Math.Max(weightScale, weight);
            }
            var span = new HomogeneousPoint2d[degree + 1];
            for (var i = 0; i < span.Length; i++)
            {
                var point = piece.ControlPoints[i];
                var local = frame.ToLocal(point);
                var uncertainty = (Math.Abs(point.X) + Math.Abs(point.Y) + Math.Abs(point.Z) + originLength) * (Roundoff * 256);
                var w = weights.IsEmpty ? 1 : weights[i] / weightScale;
                if (!(w >= 1e-12 && local.IsFinite && Math.Abs(local.Z - level) + uncertainty <= tolerance))
                    return false;
                error = Math.Max(error, uncertainty);
                span[reversed ? span.Length - i - 1 : i] = new(new(local.X * w, local.Y * w), w);
            }
            spans[reversed ? spanCount - j - 1 : j] = span;
        }
        return error < tolerance * .1;
    }

    private static bool ProvesLine(HomogeneousPoint2d[] span, Point2d a, Point2d b, double tolerance, double error)
    {
        var chord = b.OffsetFrom(a);
        var length = chord.Length;
        var unit = new Vector2d(chord.X / length, chord.Y / length);
        var projected = new Interval[span.Length];
        var weights = new Interval[span.Length];
        for (var i = 0; i < span.Length; i++)
        {
            var offset = PointOf(span[i]).OffsetFrom(a);
            var along = offset.Dot(unit);
            if (!(Math.Abs(offset.Cross(unit)) + error <= tolerance &&
                  along >= -tolerance + error && along <= length + tolerance - error))
                return false;
            projected[i] = along * span[i].Weight;
            weights[i] = span[i].Weight;
        }
        var bound = error * span.Length * span.Length * 32;
        return Determinant(weights, projected).All(value => value.Low > bound);
    }

    private PlanarProfileSegment[]? ReadArc(ICurve3d source, ICurve3d? label, double ts, double te,
        HomogeneousPoint2d[][] spans, Point2d a, Point2d b, double tolerance, double error, bool combineFullTurn)
    {
        var circle = source switch
        {
            Circle3d exact => exact,
            CircularArc3d exact => exact.Circle,
            _ => label is Circle3d named ? named : default,
        };
        Point2d center;
        double radius;
        if (circle.Radius > 0 && circle.Radius * circle.Frame.ZAxis.Cross(frame.ZAxis).Length <= tolerance)
        {
            center = frame.DropToPlane(circle.Center);
            radius = circle.Radius;
        }
        else
        {
            var q = frame.DropToPlane(source.Evaluate(double.Lerp(ts, te, 5d / 16))).OffsetFrom(a);
            var r = frame.DropToPlane(source.Evaluate(double.Lerp(ts, te, 11d / 16))).OffsetFrom(a);
            var det = 2 * q.Cross(r);
            if (!(Math.Abs(det) >= 1e-300 && double.IsFinite(det)))
                return null;
            var offset = new Vector2d((q.LengthSquared * r.Y - r.LengthSquared * q.Y) / det,
                (q.X * r.LengthSquared - r.X * q.LengthSquared) / det);
            center = a.Along(offset, 1);
            radius = offset.Length;
        }
        if (!(double.IsFinite(radius) && radius > tolerance && double.IsFinite(center.X) && double.IsFinite(center.Y)))
            return null;

        var sweep = 0d;
        foreach (var span in spans)
        {
            if (ReadCircleSweep(span, center, radius, tolerance, error) is not { } part || sweep * part < 0)
                return null;
            sweep += part;
        }
        var start = PrincipalAngle(Math.Atan2(a.Y - center.Y, a.X - center.X));
        var arc = new ProfileArc(center, radius, start, sweep);
        var angularTolerance = tolerance / radius;
        if (!(arc.End.DistanceTo(b) + error <= Math.Min(tolerance, 5e-7) &&
              Math.Abs(sweep) <= Math.Tau + angularTolerance && Math.Abs(sweep) >= angularTolerance))
            return null;
        if (a.DistanceTo(b) >= tolerance)
            return [arc];
        if (Math.Abs(Math.Abs(sweep) - Math.Tau) > angularTolerance)
            return null;
        if (combineFullTurn)
            return [arc with { SweepRadians = Math.CopySign(Math.Tau, sweep) }];
        var half = Math.CopySign(Math.PI, sweep);
        return [arc with { SweepRadians = half }, new ProfileArc(center, radius, PrincipalAngle(start + half), half)];
    }

    private double? ReadCircleSweep(HomogeneousPoint2d[] span, Point2d center, double radius, double tolerance, double error)
    {
        var sweep = 0d;
        var pending = new Stack<(HomogeneousPoint2d[] Controls, int Depth)>();
        pending.Push((span, 0));
        while (pending.TryPop(out var next))
        {
            var (controls, depth) = next;
            var n = controls.Length;
            if (!Charge(n))
                return null;
            var x = new Interval[n];
            var y = new Interval[n];
            var w = new Interval[n];
            var minWeight = 1d;
            var extent = 0d;
            for (var i = 0; i < n; i++)
            {
                w[i] = controls[i].Weight;
                x[i] = (Interval)controls[i].Numerator.X - (Interval)center.X * w[i];
                y[i] = (Interval)controls[i].Numerator.Y - (Interval)center.Y * w[i];
                extent = Math.Max(extent, Math.Max(x[i].Magnitude, y[i].Magnitude));
                minWeight = Math.Min(minWeight, w[i].Low);
            }
            var uncertainty = error + (center.OffsetFrom(default).Length + radius) * (Roundoff * 128) * (depth + 1) * n;
            var budget = tolerance - uncertainty;
            var limit = (minWeight * minWeight) * budget * (2 * radius - budget);
            var xx = RoundedBernstein.Product(x, x);
            var yy = RoundedBernstein.Product(y, y);
            var ww = RoundedBernstein.Product(w, w);
            var radiusSquared = ((Interval)radius).Square();
            if (!(minWeight >= 1e-12 && budget > 0 && limit > 0 && double.IsFinite(limit)))
                return null;
            for (var i = 0; i < xx.Length; i++)
                if (!((xx[i] + yy[i] - radiusSquared * ww[i]).Magnitude <= limit))
                    return null;
            var angular = Determinant(x, y);
            var bound = uncertainty * extent * n * n * 32;
            var positive = angular.All(value => value.Low > bound);
            var negative = angular.All(value => value.High < -bound);
            var a = PointOf(controls[0]).OffsetFrom(center);
            var b = PointOf(controls[^1]).OffsetFrom(center);
            var midway = new Vector2d(a.X + b.X, a.Y + b.Y);
            var length = midway.Length;
            if ((positive || negative) && length > radius * 1e-8 &&
                controls.All(control => PointOf(control).OffsetFrom(center).Dot(midway) > uncertainty * length))
            {
                var part = Math.Atan2(a.Cross(b), a.Dot(b));
                if (!(positive ? part > 0 : part < 0) || sweep * part < 0)
                    return null;
                sweep += part;
                continue;
            }
            if (depth >= 12)
                return null;
            var (left, right) = SplitHalf(controls);
            pending.Push((right, depth + 1));
            pending.Push((left, depth + 1));
        }
        return sweep;
    }

    private static PlanarProfileSegment[]? ReadFreeFormSpans(HomogeneousPoint2d[][] spans, Point2d a, Point2d b, double tolerance)
    {
        if (spans.Length == 1)
            return ReadFreeForm(spans[0], a, b, tolerance) is { } segment ? [segment] : null;
        var usable = spans.Where(span => PointOf(span[0]).DistanceTo(PointOf(span[^1])) > tolerance).ToArray();
        if (usable.Length < 2)
            return null;
        var result = new PlanarProfileSegment[usable.Length];
        var start = a;
        for (var i = 0; i < usable.Length; i++)
        {
            var span = usable[i];
            var end = i + 1 == usable.Length ? b : PointOf(span[^1]);
            var piece = ReadFreeForm(span, start, end, tolerance);
            if (piece is null && IsPolynomial(span) && OffChord([.. span.Select(PointOf)]) <= tolerance)
                piece = new ProfileLine(start, end);
            if (piece is null)
                return null;
            result[i] = piece;
            start = end;
        }
        return result;
    }

    private static PlanarProfileSegment? ReadFreeForm(HomogeneousPoint2d[] span, Point2d a, Point2d b, double tolerance)
    {
        var points = span.Select(PointOf).ToArray();
        if (!(points[0].DistanceTo(a) <= tolerance && points[^1].DistanceTo(b) <= tolerance &&
              points[0].DistanceTo(points[^1]) > tolerance && OffChord(points) > tolerance))
            return null;
        var polynomial = IsPolynomial(span);
        if (points.Length == 3)
        {
            var weight = polynomial ? 1 : span[1].Weight / Math.Sqrt(span[0].Weight * span[2].Weight);
            return weight > 1e-9 && double.IsFinite(weight) ? new ProfileConic(a, points[1], b, weight) : null;
        }
        if (!(polynomial && points.Length <= 10))
            return null;
        points[0] = a;
        points[^1] = b;
        return new ProfileBezier([.. points]);
    }

    private static Interval[] Determinant(Interval[] a, Interval[] b)
    {
        var ab = RoundedBernstein.Product(a, Derivative(b));
        var ba = RoundedBernstein.Product(b, Derivative(a));
        for (var i = 0; i < ab.Length; i++)
            ab[i] -= ba[i];
        return ab;

        static Interval[] Derivative(Interval[] values)
        {
            var result = new Interval[values.Length - 1];
            for (var i = 0; i < result.Length; i++)
                result[i] = (values[i + 1] - values[i]) * result.Length;
            return result;
        }
    }

    private static (HomogeneousPoint2d[] Left, HomogeneousPoint2d[] Right) SplitHalf(HomogeneousPoint2d[] controls)
    {
        var left = new HomogeneousPoint2d[controls.Length];
        var right = new HomogeneousPoint2d[controls.Length];
        var row = (HomogeneousPoint2d[])controls.Clone();
        left[0] = row[0];
        right[^1] = row[^1];
        for (var j = 1; j < row.Length; j++)
        {
            for (var i = 0; i < row.Length - j; i++)
                row[i] = new(new(double.Lerp(row[i].Numerator.X, row[i + 1].Numerator.X, .5),
                    double.Lerp(row[i].Numerator.Y, row[i + 1].Numerator.Y, .5)), double.Lerp(row[i].Weight, row[i + 1].Weight, .5));
            left[j] = row[0];
            right[^(j + 1)] = row[row.Length - j - 1];
        }
        return (left, right);
    }

    internal static double PrincipalAngle(double angle)
    {
        if (angle > -Math.PI && angle <= Math.PI)
            return angle;
        var mod = angle % Math.Tau;
        if (mod < 0)
            mod += Math.Tau;
        return mod > Math.PI ? mod - Math.Tau : mod;
    }

    private static double OffChord(Point2d[] points)
    {
        var chord = points[^1].OffsetFrom(points[0]);
        var length = chord.Length;
        return length > 0 ? points.Max(point => Math.Abs(chord.Cross(point.OffsetFrom(points[0])))) / length : double.PositiveInfinity;
    }

    private static Point2d PointOf(HomogeneousPoint2d p) => new(p.Numerator.X / p.Weight, p.Numerator.Y / p.Weight);

    private static bool IsPolynomial(HomogeneousPoint2d[] span) => span.All(control => Math.Abs(control.Weight - 1) <= 1e-12);

    private static bool IsRational(HomogeneousPoint2d[] span) =>
        1 - span.Min(control => control.Weight) > Roundoff * 64;

    private bool Charge(long count)
    {
        if (count > _work)
            return false;
        _work -= (int)count;
        return true;
    }
}
