// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SectionJet and normal_section in SolidCore's eval/normal_section.rs.

namespace TedToolkit.Geometry;

/// <summary>The signed normal curvature and its first two arc-length derivatives at one point.</summary>
/// <param name="Curvature">The curvature, positive when the section bends toward the chosen normal.</param>
/// <param name="CurvatureChange">The derivative of curvature with respect to arc length in the section direction.</param>
/// <param name="CurvatureChangeRate">The second derivative of curvature with respect to arc length.</param>
public readonly record struct SurfaceNormalSectionJet(double Curvature, double CurvatureChange, double CurvatureChangeRate);

public sealed partial class BSplineSurface
{
    /// <summary>Evaluates curvature through its second arc-length derivative on a normal section.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="direction">The finite spatial direction whose tangent projection orients the section.</param>
    /// <param name="section">The curvature and its derivatives, or the default value on failure.</param>
    /// <param name="sideU">The span at an interior U knot. A domain endpoint uses its in-domain limit.</param>
    /// <param name="sideV">The span at an interior V knot. A domain endpoint uses its in-domain limit.</param>
    /// <returns>True when a regular section can be resolved from the partials through fourth order.</returns>
    public bool TryEvaluateNormalSectionJet(double u, double v, Vector3d direction, out SurfaceNormalSectionJet section,
        SplineKnotSide sideU = SplineKnotSide.Right, SplineKnotSide sideV = SplineKnotSide.Right)
    {
        section = default;
        if (!TryEvaluateNormal(u, v, out var normal, sideU, sideV) || !direction.TryNormalizeDirection(out var unit) ||
            !normal.Cross(unit).Cross(normal).TryNormalizeDirection(out var tangent))
            return false;
        Span<Vector3d> partials = stackalloc Vector3d[NormalSectionJetEvaluation.PartialCount];
        EvaluateDerivatives(u, v, NormalSectionJetEvaluation.Order, partials, sideU, sideV);
        return NormalSectionJetEvaluation.TryEvaluate(partials, normal, tangent, out section);
    }
}

internal static class NormalSectionJetEvaluation
{
    internal const int Order = 4;
    internal const int PartialCount = 14;
    private const int Stride = Order + 1;
    private static ReadOnlySpan<double> Factorials => [1, 1, 2, 6, 24];

    internal static bool TryEvaluate(ReadOnlySpan<Vector3d> partials, Vector3d normal, Vector3d tangent,
        out SurfaceNormalSectionJet section)
    {
        section = default;
        var cut = tangent.Cross(normal);
        var du = partials[Order];
        var dv = partials[0];
        var m11 = du.Dot(tangent);
        var m12 = dv.Dot(tangent);
        var m21 = du.Dot(cut);
        var m22 = dv.Dot(cut);
        var determinant = m11 * m22 - m12 * m21;
        var scale = du.Length * dv.Length;
        if (!(Math.Abs(determinant) > 1e-12 * scale) || !double.IsFinite(scale))
            return false;

        Span<double> u = stackalloc double[Stride];
        Span<double> v = stackalloc double[Stride];
        Span<double> height = stackalloc double[Stride];
        Span<double> uPowers = stackalloc double[Stride * Stride];
        Span<double> vPowers = stackalloc double[Stride * Stride];
        u.Clear();
        v.Clear();

        // Solve the tangent-coordinate and cutting-plane constraints one Taylor coefficient at a time.
        for (var order = 1; order <= Order; order++)
        {
            FillPowers(u, uPowers, order);
            FillPowers(v, vPowers, order);
            var rest = ReadNonlinearCoefficient(partials, uPowers, vPowers, order);
            var forward = (order == 1 ? 1 : 0) - rest.Dot(tangent);
            var across = -rest.Dot(cut);
            u[order] = (forward * m22 - m12 * across) / determinant;
            v[order] = (m11 * across - forward * m21) / determinant;
            height[order] = rest.Dot(normal);
        }

        var curvature = 2 * height[2];
        var change = 6 * height[3];
        var rate = 24 * height[4] - 3 * (curvature * curvature * curvature);
        if (!(double.IsFinite(curvature) && double.IsFinite(change) && double.IsFinite(rate)))
            return false;
        section = new(curvature, change, rate);
        return true;
    }

    private static void FillPowers(ReadOnlySpan<double> series, Span<double> powers, int order)
    {
        powers.Clear();
        powers[0] = 1;
        for (var power = 1; power <= order; power++)
        {
            var previous = (power - 1) * Stride;
            var current = power * Stride;
            for (var k = power; k <= order; k++)
                for (var i = power - 1; i < k; i++)
                    powers[current + k] += powers[previous + i] * series[k - i];
        }
    }

    private static Vector3d ReadNonlinearCoefficient(ReadOnlySpan<Vector3d> partials, ReadOnlySpan<double> uPowers,
        ReadOnlySpan<double> vPowers, int order)
    {
        var result = new Vector3d();
        var index = -1;
        for (var uOrder = 0; uOrder <= Order; uOrder++)
            for (var vOrder = 0; vOrder <= Order - uOrder; vOrder++, index++)
            {
                if (uOrder + vOrder < 2 || uOrder + vOrder > order)
                    continue;
                var coefficient = 0d;
                for (var i = uOrder; i <= order - vOrder; i++)
                    coefficient += uPowers[uOrder * Stride + i] * vPowers[vOrder * Stride + order - i];
                result = result.Add(partials[index].Scale(coefficient / (Factorials[uOrder] * Factorials[vOrder])));
            }
        return result;
    }
}
