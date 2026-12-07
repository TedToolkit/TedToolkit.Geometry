// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the direction field along the inflection conic in SolidCore's blend_corner/mixed.rs.

namespace TedToolkit.Geometry;

internal static partial class MixedRoundCorner
{
    internal static (HomogeneousBSplineCurve Planar, HomogeneousBSplineCurve Seam) CreateSharedRibbonDirections(
        BSplineCurve conic, Vector3d planeNormal, Vector3d alongConvexEdge, Vector3d seam, Vector3d outward,
        Vector3d concaveTrimTangent)
    {
        if (conic.Degree != 2 || conic.ControlPoints.Length != 3 || conic.DomainStart != 0 || conic.DomainEnd != 1)
            throw new ArgumentException("The shared direction requires a quadratic Bézier conic on the unit interval.", nameof(conic));
        var controls = conic.ControlPoints;
        var vertex = controls[^1];
        if (!planeNormal.TryNormalizeDirection(out var normal) ||
            !normal.Cross(alongConvexEdge).TryNormalizeDirection(out var wallNormal) ||
            !seam.TryNormalizeDirection(out var up))
            throw new ArgumentException("The common plane, wall, and seam must provide regular directions.");
        if (wallNormal.Dot(controls[0].OffsetFrom(vertex)) < 0)
            wallNormal = wallNormal.Scale(-1);
        if (up.Dot(outward) < 0)
            up = up.Scale(-1);

        ReadOnlySpan<double> weights = conic.Weights.IsEmpty ? [1d, 1d, 1d] : conic.Weights;
        Span<Vector3d> numerators = stackalloc Vector3d[3];
        Span<double> distances = stackalloc double[3];
        for (var i = 0; i < numerators.Length; i++)
        {
            numerators[i] = controls[i].OffsetFrom(vertex).Scale(weights[i]);
            distances[i] = wallNormal.Dot(numerators[i]);
        }
        ReadOnlySpan<Vector3d> rates = [numerators[1].Subtract(numerators[0]).Scale(2), numerators[2].Subtract(numerators[1]).Scale(2)];
        ReadOnlySpan<double> weightRates = [2 * (weights[1] - weights[0]), 2 * (weights[2] - weights[1])];
        var tangent = MultiplyBezier(rates, weights);
        var correction = MultiplyBezier(numerators, weightRates);
        for (var i = 0; i < tangent.Length; i++)
            tangent[i] = normal.Cross(tangent[i].Subtract(correction[i]));

        var planar = MultiplyBezier(tangent, distances);
        if (planar[0].Dot(concaveTrimTangent) < 0)
            for (var i = 0; i < planar.Length; i++)
                planar[i] = planar[i].Scale(-1);

        ReadOnlySpan<Vector3d> line = [default, up];
        var rising = MultiplyBezier(MultiplyBezier(line, weights), weights);
        return (AsHomogeneousBezier(planar), AsHomogeneousBezier(rising));
    }

    private static Vector3d[] MultiplyBezier(ReadOnlySpan<Vector3d> field, ReadOnlySpan<double> factor)
    {
        var product = new Vector3d[field.Length + factor.Length - 1];
        Span<double> blend = stackalloc double[Math.Min(field.Length, factor.Length)];
        for (var row = 0; row < product.Length; row++)
        {
            var first = SplineControlNet.FillProductWeights(field.Length - 1, factor.Length - 1, row, blend, out var count);
            for (var i = 0; i < count; i++)
            {
                var index = first + i;
                product[row] = product[row].Add(field[index].Scale(factor[row - index] * blend[i]));
            }
        }
        return product;
    }

    private static HomogeneousBSplineCurve AsHomogeneousBezier(Vector3d[] field)
    {
        var points = Array.ConvertAll(field, vector => new HomogeneousPoint3d(vector, 0));
        var knots = new double[2 * points.Length];
        knots.AsSpan(points.Length).Fill(1);
        return new(points.Length - 1, points, knots);
    }

    private static HomogeneousBSplineCurve CombineSharedRibbonDirections(HomogeneousBSplineCurve planar,
        HomogeneousBSplineCurve seam, double rate)
    {
        if (planar.Degree != seam.Degree || !planar.Knots.SequenceEqual(seam.Knots))
            throw new ArgumentException("The shared direction components must have compatible spline nets.");
        var points = new HomogeneousPoint3d[planar.ControlPoints.Length];
        for (var i = 0; i < points.Length; i++)
        {
            var a = planar.ControlPoints[i];
            var b = seam.ControlPoints[i];
            points[i] = new(a.Numerator.Add(b.Numerator.Scale(rate)), Math.FusedMultiplyAdd(b.Weight, rate, a.Weight));
        }
        return new(planar.Degree, points, planar.Knots);
    }
}
