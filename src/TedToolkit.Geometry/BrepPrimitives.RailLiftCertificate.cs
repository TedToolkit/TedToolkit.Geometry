// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the knot cuts, Bernstein diagonal and positive rational bounds in nurbs/certificate.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    internal static bool TryBoundRailLift(BSplineCurve rail, BSplineSurface surface, RailNode start, RailNode end,
        CancellationToken cancellationToken, out double bound)
    {
        bound = 0;
        // The product's binomial integers are exactly representable in this range.
        const int maximumProductDegree = 56;
        if (rail.Degree + surface.DegreeU + surface.DegreeV > maximumProductDegree)
            return false;

        var cuts = new SortedDictionary<double, (double? U, double? V)> { [end.Parameter] = (end.Uv.X, end.Uv.Y) };
        foreach (var knot in rail.Knots)
            if (start.Parameter < knot && knot < end.Parameter)
                cuts.TryAdd(knot, default);
        if (!AddSurfaceCuts(surface.KnotsU, start.Uv.X, end.Uv.X, alongU: true) ||
            !AddSurfaceCuts(surface.KnotsV, start.Uv.Y, end.Uv.Y, alongU: false))
            return false;

        var before = start;
        var origin = rail.Evaluate(start.Parameter);
        foreach (var (parameter, chart) in cuts)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var fraction = (parameter - start.Parameter) / (end.Parameter - start.Parameter);
            var after = new RailNode(parameter, new(chart.U ?? double.Lerp(start.Uv.X, end.Uv.X, fraction),
                chart.V ?? double.Lerp(start.Uv.Y, end.Uv.Y, fraction)));
            if (!TryReadRailLiftControls(rail, surface, before, after, origin, out var lifted, out var guide) ||
                !TryBoundRailDiscrepancy(lifted, guide, out var pieceBound))
                return false;
            bound = Math.Max(bound, pieceBound);
            before = after;
        }
        return true;

        bool AddSurfaceCuts(ReadOnlySpan<double> knots, double lower, double upper, bool alongU)
        {
            foreach (var knot in knots)
            {
                if (!(Math.Min(lower, upper) < knot && knot < Math.Max(lower, upper)))
                    continue;
                var parameter = double.Lerp(start.Parameter, end.Parameter, (knot - lower) / (upper - lower));
                if (!(start.Parameter < parameter && parameter < end.Parameter))
                    return false;
                cuts.TryGetValue(parameter, out var chart);
                var previous = alongU ? chart.U : chart.V;
                if (previous.HasValue && previous != knot)
                    return false;
                cuts[parameter] = alongU ? (knot, chart.V) : (chart.U, knot);
            }
            return true;
        }
    }

    private static bool TryReadRailLiftControls(BSplineCurve rail, BSplineSurface surface, RailNode start, RailNode end,
        Point3d origin, out RoundedSplineControl[] lifted, out RoundedSplineControl[] guide)
    {
        lifted = guide = [];
        var u = new ParameterInterval(start.Uv.X, end.Uv.X);
        var v = new ParameterInterval(start.Uv.Y, end.Uv.Y);
        var range = new ParameterInterval(start.Parameter, end.Parameter);
        var degreeU = surface.DegreeU;
        var degreeV = surface.DegreeV;
        if (!TryReadSpan(surface.KnotsU, degreeU, u, out var firstU) ||
            !TryReadSpan(surface.KnotsV, degreeV, v, out var firstV) ||
            !TryReadSpan(rail.Knots, rail.Degree, range, out var firstRail))
            return false;

        var countV = degreeV + 1;
        var controls = new RoundedSplineControl[(degreeU + 1) * countV];
        for (var i = 0; i <= degreeU; i++)
        {
            for (var j = 0; j <= degreeV; j++)
            {
                var index = (firstU + i) * surface.ControlPointCountV + firstV + j;
                controls[i * countV + j] = LocalControl(surface.ControlPoints[index], surface.Weights.IsEmpty ? 1 : surface.Weights[index]);
            }
        }
        controls = BSplineSurface.ExtractAxis(controls, degreeU + 1, countV, firstU, surface.KnotsU, u.Min, u.Max, alongU: true);
        controls = BSplineSurface.ExtractAxis(controls, degreeU + 1, countV, firstV, surface.KnotsV, v.Min, v.Max, alongU: false);

        // Restrict the tensor patch to its diagonal, taking each axis in travel order.
        var movingU = u.Length == 0 ? 0 : degreeU;
        var movingV = v.Length == 0 ? 0 : degreeV;
        lifted = new RoundedSplineControl[movingU + movingV + 1];
        Span<Interval> factors = stackalloc Interval[Math.Min(movingU, movingV) + 1];
        for (var k = 0; k < lifted.Length; k++)
        {
            var first = RoundedBernstein.FillProductWeights(movingU, movingV, k, factors, out var count);
            for (var n = 0; n < count; n++)
            {
                var i = first + n;
                var j = k - i;
                if (start.Uv.X > end.Uv.X)
                    i = degreeU - i;
                if (start.Uv.Y > end.Uv.Y)
                    j = degreeV - j;
                lifted[k] = RoundedSplineControl.Add(lifted[k],
                    RoundedSplineControl.Scale(controls[i * countV + j], factors[n]));
            }
        }

        guide = new RoundedSplineControl[rail.Degree + 1];
        for (var i = 0; i < guide.Length; i++)
        {
            var index = firstRail + i;
            guide[i] = LocalControl(rail.ControlPoints[index], rail.Weights.IsEmpty ? 1 : rail.Weights[index]);
        }
        guide = BSplineSurface.ExtractAxis(guide, guide.Length, 1, firstRail, rail.Knots, range.Min, range.Max, alongU: true);
        return true;

        RoundedSplineControl LocalControl(Point3d point, double weight) => new(
            ((Interval)point.X - origin.X) * weight,
            ((Interval)point.Y - origin.Y) * weight,
            ((Interval)point.Z - origin.Z) * weight, weight);

        static bool TryReadSpan(ReadOnlySpan<double> knots, int degree, ParameterInterval interval, out int first)
        {
            var span = SplineBasis.FindSpan(knots, degree, interval.Min);
            first = span - degree;
            return knots[span] <= interval.Min && interval.Max <= knots[span + 1];
        }
    }

    private static bool TryBoundRailDiscrepancy(RoundedSplineControl[] lifted, RoundedSplineControl[] guide, out double bound)
    {
        bound = 0;
        var degreeS = lifted.Length - 1;
        var degreeR = guide.Length - 1;
        Span<Interval> factors = stackalloc Interval[Math.Min(degreeS, degreeR) + 1];
        for (var k = 0; k <= degreeS + degreeR; k++)
        {
            var first = RoundedBernstein.FillProductWeights(degreeS, degreeR, k, factors, out var count);
            var numerator = default(RoundedVector3d);
            var denominator = default(Interval);
            for (var n = 0; n < count; n++)
            {
                var i = first + n;
                var a = lifted[i];
                var b = guide[k - i];
                var aNumerator = new RoundedVector3d(a.X, a.Y, a.Z);
                var bNumerator = new RoundedVector3d(b.X, b.Y, b.Z);
                numerator += (aNumerator * b.Weight - bNumerator * a.Weight) * factors[n];
                denominator += (a.Weight * b.Weight) * factors[n];
            }
            if (!(denominator.Low > 0) || !denominator.IsFinite)
                return false;
            // Positive denominator controls make the projected net a convex enclosure.
            var largest = (numerator / denominator).ScaledLength().High;
            if (!double.IsFinite(largest))
                return false;
            bound = Math.Max(bound, largest);
        }
        return true;
    }
}
