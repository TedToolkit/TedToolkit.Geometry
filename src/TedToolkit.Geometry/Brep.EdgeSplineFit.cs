// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the polynomial path of SolidCore's solidcore-ops/src/curve_fit.rs::edge_as_curve.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Fits the trimmed polynomial geometry of an edge as a free spline on [0, 1].</summary>
    /// <param name="edge">The edge to fit.</param>
    /// <param name="degree">The output degree, two or three.</param>
    /// <param name="spans">The maximum span count for exact reuse, or the requested span count for a refit.</param>
    /// <param name="tolerance">The finite nonnegative model distance allowed from the edge.</param>
    /// <returns>The spline when it fits, the measured deviation, and whether it is a certified bound.</returns>
    /// <remarks>Eligible edges retain their shape after degree elevation. Refit edges use the larger of two directed sampled closest-point distances.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID, degree, span count, or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">The modeled edge has no extractable polynomial spline.</exception>
    /// <exception cref="ArithmeticException">A required computation cannot be represented at double precision.</exception>
    public (BSplineCurve? Curve, double Deviation, bool IsCertified) FitEdgeCurve(BrepEdgeId edge, int degree, int spans, double tolerance)
    {
        if (degree is not (2 or 3))
            throw new ArgumentOutOfRangeException(nameof(degree));
        ArgumentOutOfRangeException.ThrowIfLessThan(spans, 1);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var entity = RequireEdgeForQuery(edge);
        var trimmed = ReadPolynomialEdge(entity);
        var count = 0;
        var knots = trimmed.Knots;
        for (var i = 1; i < knots.Length; i++)
            if (knots[i] > knots[i - 1])
                count++;

        if (trimmed.Degree <= degree && count <= spans)
        {
            var elevated = trimmed.ElevateDegree(degree);
            var bound = trimmed.Degree == degree ? 0 : trimmed.GetCertifiedDeviationBound(elevated);
            return (bound <= tolerance ? elevated.Reparameterize(new(0, 1)) : null, bound, true);
        }

        var (fitted, _) = trimmed.RebuildUniform(degree, spans);
        var forward = fitted.EstimateMaximumGapTo(trimmed).Distance;
        var backward = trimmed.EstimateMaximumGapTo(fitted).Distance;
        var distance = Math.Max(forward, backward);
        return (distance <= tolerance ? fitted : null, distance, false);
    }

    private static BSplineCurve ReadPolynomialEdge(BrepEdge edge)
    {
        var interval = edge.Interval;
        if (!(interval.Min < interval.Max))
            throw new NotSupportedException("The edge has no positive-width spline interval.");
        return edge.Curve switch
        {
            BSplineCurve { Weights.IsEmpty: true } spline => spline.Extract(interval),
            Polyline3d polyline => polyline.ToBSplineCurve().Extract(interval),
            LineSegment3d or Line3d => new(1, [edge.Curve.Evaluate(interval.Min), edge.Curve.Evaluate(interval.Max)],
                [interval.Min, interval.Min, interval.Max, interval.Max]),
            _ => throw new NotSupportedException("The edge has no polynomial spline form."),
        };
    }
}
