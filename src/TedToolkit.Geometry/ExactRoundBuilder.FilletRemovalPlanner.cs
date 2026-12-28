// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore blend/fillet_removal/chain.rs::Band::plan and surface/implicit.rs::curve_off_bound.
// See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // Certify the proposed sharp edge before preparing either replacement trim.
    // In this chain a plane and a sphere meet in a circle. The sphere requires
    // the implicit identity. Only the plane admits the additional distance proof.
    internal static bool CertifyFilletRemovalCrest(BSplineCurve crest, SphereSurface3d sphere, PlanarSurface3d plane,
        double firstRailTolerance, double secondRailTolerance)
    {
        if (!(firstRailTolerance >= 0 && double.IsFinite(firstRailTolerance) &&
            secondRailTolerance >= 0 && double.IsFinite(secondRailTolerance)) ||
            !plane.AxisU.Cross(plane.AxisV).TryNormalizeDirection(out var normal))
            return false;

        var budget = Math.Min(firstRailTolerance, secondRailTolerance);
        var onPlane = true;
        var withinBudget = true;
        foreach (var span in crest.GetBezierSpans())
        {
            if (!OnDome(span, sphere))
                return false;
            withinBudget &= WithinPlane(span, plane.Origin, normal, budget, out var identity);
            onPlane &= identity;
        }
        // The choice is made for the complete section. When any span needs
        // the gap fallback, every span owes its normalization and evaluation slack.
        return onPlane || withinBudget;
    }

    // surface/implicit.rs::moved. Use a span's homogeneous controls at the
    // authored coordinate scale, including the terms that cancel on translation.
    private static Vector3d[] ReadCrestOffsets(BSplineCurve span, Point3d origin, out double[] weights,
        out double size, out double absolute)
    {
        var offsets = new Vector3d[span.ControlPoints.Length];
        weights = new double[offsets.Length];
        size = absolute = 0;
        for (var i = 0; i < offsets.Length; i++)
        {
            var weight = span.Weights.IsEmpty ? 1 : span.Weights[i];
            weights[i] = weight;
            var numerator = span.ControlPoints[i].OffsetFrom(default).Scale(weight);
            offsets[i] = numerator.Subtract(origin.OffsetFrom(default).Scale(weight));
            size = Math.Max(size, offsets[i].MaximumMagnitude);
            absolute = Math.Max(absolute, numerator.MaximumMagnitude + origin.MaximumMagnitude * weight);
        }
        absolute = Math.Max(absolute, size);
        return offsets;
    }

    private static bool OnDome(BSplineCurve span, SphereSurface3d sphere)
    {
        // Every Bernstein coefficient of |H - O W|² - r²W² must fit the
        // span's arithmetic allowance. A rail zone cannot relax the sphere test.
        var delta = ReadCrestOffsets(span, sphere.Frame.Origin, out var weights, out var size, out var absolute);
        var x = Array.ConvertAll(delta, point => point.X);
        var y = Array.ConvertAll(delta, point => point.Y);
        var z = Array.ConvertAll(delta, point => point.Z);
        var xx = BernsteinPolynomial.Multiply(x, x);
        var yy = BernsteinPolynomial.Multiply(y, y);
        var zz = BernsteinPolynomial.Multiply(z, z);
        var ww = BernsteinPolynomial.Multiply(weights, weights);
        var radius = sphere.Radius;
        var extent = radius * weights.Max();
        var scale = (size + extent) * (absolute + extent);
        var error = CertifiedGeometry.Gamma(8 * weights.Length + 16) * scale;
        if (!double.IsFinite(error))
            return false;
        for (var i = 0; i < xx.Length; i++)
        {
            var residual = xx[i] + yy[i] + zz[i] - radius * radius * ww[i];
            if (!(Math.Abs(residual) <= error))
                return false;
        }
        return true;
    }

    private static bool WithinPlane(BSplineCurve span, Point3d origin, Vector3d normal, double budget, out bool identity)
    {
        var delta = ReadCrestOffsets(span, origin, out var weights, out _, out var absolute);
        var error = CertifiedGeometry.Gamma(4 * weights.Length + 16) * absolute;
        var top = 0d;
        foreach (var point in delta)
            top = Math.Max(top, Math.Abs(point.Dot(normal)));
        identity = double.IsFinite(error) && top <= error;
        if (!(double.IsFinite(error) && double.IsFinite(top)))
            return false;

        // Positive Bernstein weights give W(t) >= min W_i on the entire
        // interval. Charge normalization of the normal and rational evaluation.
        var least = weights.Min();
        var largest = weights.Max();
        var epsilon = Math.BitIncrement(1d) - 1;
        if (!(least >= Math.ScaleB(1, -1022) && error >= Math.ScaleB(1, -970)))
            return false;
        var residual = ((RoundedInterval)top).TightAdd(error).TightDivide(least);
        var distance = residual.TightDivide(normal.Length * (1 - 4 * epsilon)).High;
        var slack = 2 * CertifiedGeometry.Gamma(4 * span.Degree + 4) * absolute * (1 + largest / least) / least;
        var bound = (distance + slack) * (1 + 8 * epsilon);
        return double.IsFinite(bound) && bound <= budget;
    }
}
