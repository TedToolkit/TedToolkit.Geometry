// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts offset/offset_executive/reach/net.rs::{line_meets,rows_through,row_meets}.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.RoundedVector3d;
using Jet = TedToolkit.Geometry.SurfaceCertification.GapSurfaceJet;

namespace TedToolkit.Geometry;

internal static class LocalOffsetSplineSections
{
    internal static double BoundEdge(BSplineCurve curve, Plane3d plane, LocalOffsetSplineNet net, double tolerance,
        CancellationToken cancellationToken)
    {
        var pending = new Stack<(ParameterInterval Range, int Depth)>(curve.GetBezierSpans().Reverse()
            .Select(span => (new ParameterInterval(span.DomainStart, span.DomainEnd), 0)));
        var reached = 0d;
        var attained = 0d;
        var seen = 0;
        Point2d? guess = null;
        while (pending.TryPop(out var piece))
        {
            cancellationToken.ThrowIfCancellationRequested();
            seen++;
            var (range, depth) = piece;
            var middle = range.Midpoint;
            var proved = TryBoundPiece(range, out var upper, out var lower);
            attained = Math.Max(attained, lower);
            if ((!proved || upper > Math.Max(reached, attained + tolerance)) && depth < 36 &&
                seen + pending.Count + 2 <= 4096 && range.Min < middle && middle < range.Max)
            {
                pending.Push((new(middle, range.Max), depth + 1));
                pending.Push((new(range.Min, middle), depth + 1));
            }
            else if (!proved)
                throw new NotSupportedException("The spline meeting could not be bounded over the whole edge.");
            else
                reached = Math.Max(reached, upper);
        }
        return reached;

        bool TryBoundPiece(ParameterInterval range, out double upper, out double lower)
        {
            upper = lower = 0;
            var at = range.Midpoint;
            if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, new(range.Min, range.Max), 2, out var over) ||
                !SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, at, 2, out var mid) ||
                !TrySolve(net, new(plane), new(over.Position, over.First), Midpoint(mid.Position), Midpoint(mid.First).OffsetFrom(default),
                    ref guess, out var hit, out var hitBox))
                return false;

            var movement = hit.Position - over.Position;
            upper = movement.ScaledLength().High;
            if (TrySolve(net, new(plane), new(mid.Position, mid.First), Midpoint(mid.Position), Midpoint(mid.First).OffsetFrom(default),
                    ref guess, out var middleHit, out var middleBox) && hitBox.Contains(middleBox.Min) && hitBox.Contains(middleBox.Max))
            {
                var atMiddle = middleHit.Position - mid.Position;
                lower = atMiddle.ScaledLength().Low;
                var normal = new Vector(plane.Normal);
                var a = normal.Dot(hit.U);
                var b = normal.Dot(hit.V);
                var c = over.First.Dot(hit.U);
                var d = over.First.Dot(hit.V);
                var det = a * d - b * c;
                if (det.Low > 0 || det.High < 0)
                {
                    // Differentiate n·(S−O)=0 and C'·(S−C)=0 along the certified branch.
                    var rhs = over.First.LengthSquared() - over.Second.Dot(movement);
                    var rate = hit.V * (a * rhs / det) - hit.U * (b * rhs / det) - over.First;
                    var travelled = atMiddle + rate * (new Interval(range.Min, range.Max) - at);
                    upper = Math.Min(upper, travelled.ScaledLength().High);
                }
            }
            return double.IsFinite(upper);
        }
    }

    internal static double BoundCorner(Point3d vertex, Plane3d first, Plane3d second, LocalOffsetSplineNet net, double tolerance)
    {
        if (TryBoundary(first, second, out var reach) || TryBoundary(second, first, out reach))
            return reach;
        Point2d? guess = null;
        if (TrySolve(net, new(first), new(second), second.Origin, second.Normal, ref guess, out var hit, out _, vertex))
            return (hit.Position - new Vector(vertex)).ScaledLength().High;
        throw new NotSupportedException("The two planes' meeting with the spline could not be bounded at the vertex.");

        bool TryBoundary(Plane3d containing, Plane3d cutting, out double distance)
        {
            distance = 0;
            Span<double> center = stackalloc double[1];
            Span<double> inverse = stackalloc double[1];
            Span<Interval> box = stackalloc Interval[1];
            Span<Interval> region = stackalloc Interval[1];
            for (var side = 0; side < 4; side++)
            {
                var row = net.Boundary(side);
                var onPlane = true;
                foreach (var cp in row.ControlPoints)
                    onPlane &= OffsetSectionGeometry.PlaneDistance(cp, new(containing)) <= tolerance;
                if (!onPlane)
                    continue;
                var range = new ParameterInterval(row.DomainStart, row.DomainEnd);
                var nearest = range.Min;
                var closest = double.PositiveInfinity;
                for (var i = 0; i <= 8; i++)
                {
                    var sample = range.Evaluate(i / 8d);
                    var gap = row.Evaluate(sample).OffsetFrom(vertex).Length;
                    if (gap < closest)
                        (nearest, closest) = (sample, gap);
                }
                if (closest > tolerance && row.SearchClosestPointFrom(vertex, nearest, tolerance, 1e-8).Best is { } candidate)
                    nearest = candidate.Parameters.Min;
                if (!SurfaceCertification.TryReadGapCurveJetAcrossSpans(row, nearest, 0, out var witness) ||
                    (witness.Position - new Vector(vertex)).ScaledLength().High > tolerance)
                    continue;

                var alongV = side < 2;
                var fixedAxis = side switch { 0 => net.Domain.Min.X, 1 => net.Domain.Max.X, 2 => net.Domain.Min.Y, _ => net.Domain.Max.Y };
                var cut = new Cut(cutting);
                var seed = nearest;
                var minimum = double.PositiveInfinity;
                for (var i = 0; i <= 8; i++)
                {
                    var at = range.Evaluate(i / 8d);
                    var gap = Math.Abs(row.Evaluate(at).OffsetFrom(cutting.Origin).Dot(cutting.Normal));
                    if (gap < minimum)
                        (seed, minimum) = (at, gap);
                }
                if (!KrawczykRootSolver.TryFindCenter([seed], Linearize, center, inverse) ||
                    !KrawczykRootSolver.TryCertify(center, inverse, Value, Derivative, box, region) || !Read(box[0], out var result))
                    continue;
                distance = (result.Position - new Vector(vertex)).ScaledLength().High;
                return double.IsFinite(distance);

                bool Read(Interval station, out Jet part) => alongV
                    ? net.TryJet(fixedAxis, station, out part) : net.TryJet(station, fixedAxis, out part);
                bool Linearize(ReadOnlySpan<double> at, Span<double> values, Span<double> derivative)
                {
                    if (!Read(at[0], out var part))
                        return false;
                    values[0] = Midpoint(cut.Evaluate(part.Position));
                    derivative[0] = Midpoint(cut.Normal.Dot(alongV ? part.V : part.U));
                    return true;
                }
                bool Value(ReadOnlySpan<Interval> at, Span<Interval> values)
                {
                    if (!Read(at[0], out var part))
                        return false;
                    values[0] = cut.Evaluate(part.Position);
                    return true;
                }
                bool Derivative(ReadOnlySpan<Interval> at, Span<Interval> values)
                {
                    if (!Read(at[0], out var part))
                        return false;
                    values[0] = cut.Normal.Dot(alongV ? part.V : part.U);
                    return true;
                }
            }
            return false;
        }
    }

    private static bool TrySolve(LocalOffsetSplineNet net, Cut first, Cut second, Point3d origin, Vector3d normal,
        ref Point2d? guess, out Jet result, out Bounds2d bounds, Point3d? preferred = null)
    {
        result = default;
        bounds = default;
        var nominal = new Cut(new Vector(origin), new Vector(normal));
        Span<double> center = stackalloc double[2];
        Span<double> inverse = stackalloc double[4];
        Span<Interval> box = stackalloc Interval[2];
        Span<Interval> region = stackalloc Interval[2];
        foreach (var seed in Seeds(net, first, nominal, preferred ?? origin, guess))
        {
            if (!KrawczykRootSolver.TryFindCenter([seed.X, seed.Y], Linearize, center, inverse))
                continue;
            guess = new(center[0], center[1]);
            if (KrawczykRootSolver.TryCertify(center, inverse, Values, Derivatives, box, region) && net.TryJet(box[0], box[1], out result))
            {
                bounds = new(box[0].Low, box[1].Low, box[0].High, box[1].High);
                return true;
            }
        }
        return false;

        bool Linearize(ReadOnlySpan<double> at, Span<double> values, Span<double> derivative)
        {
            if (!net.TryJet(at[0], at[1], out var jet))
                return false;
            values[0] = Midpoint(first.Evaluate(jet.Position));
            values[1] = Midpoint(nominal.Evaluate(jet.Position));
            derivative[0] = Midpoint(first.Normal.Dot(jet.U));
            derivative[1] = Midpoint(first.Normal.Dot(jet.V));
            derivative[2] = Midpoint(nominal.Normal.Dot(jet.U));
            derivative[3] = Midpoint(nominal.Normal.Dot(jet.V));
            return true;
        }
        bool Values(ReadOnlySpan<Interval> at, Span<Interval> values)
        {
            if (!net.TryJet(at[0], at[1], out var jet))
                return false;
            values[0] = first.Evaluate(jet.Position);
            values[1] = second.Evaluate(jet.Position);
            return true;
        }
        bool Derivatives(ReadOnlySpan<Interval> at, Span<Interval> terms)
        {
            if (!net.TryJet(at[0], at[1], out var jet))
                return false;
            terms[0] = first.Normal.Dot(jet.U);
            terms[1] = first.Normal.Dot(jet.V);
            terms[2] = second.Normal.Dot(jet.U);
            terms[3] = second.Normal.Dot(jet.V);
            return true;
        }
    }

    private static IEnumerable<Point2d> Seeds(LocalOffsetSplineNet net, Cut a, Cut b, Point3d point, Point2d? prior)
    {
        if (prior is { } guess)
            yield return guess;
        var grid = new List<(Point2d Parameters, double Residual, double Distance)>();
        for (var i = 0; i <= 8; i++)
            for (var j = 0; j <= 8; j++)
            {
                var uv = new Point2d(net.Domain.U.Evaluate(i / 8d), net.Domain.V.Evaluate(j / 8d));
                if (net.TryJet(uv.X, uv.Y, out var jet))
                    grid.Add((uv, double.Hypot(a.Evaluate(jet.Position).Magnitude, b.Evaluate(jet.Position).Magnitude),
                        (jet.Position - new Vector(point)).ScaledLength().High));
            }
        foreach (var seed in grid.OrderBy(entry => entry.Residual).ThenBy(entry => entry.Distance).Take(8))
            yield return seed.Parameters;
    }

    private readonly record struct Cut(Vector Origin, Vector Normal)
    {
        internal Cut(Plane3d plane) : this(new Vector(plane.Origin), new Vector(plane.Normal)) { }
        internal Interval Evaluate(Vector point) => (point - Origin).Dot(Normal);
    }

    private static Point3d Midpoint(Vector range) => new(Midpoint(range.X), Midpoint(range.Y), Midpoint(range.Z));
    private static double Midpoint(Interval range) => double.Lerp(range.Low, range.High, .5);
}
