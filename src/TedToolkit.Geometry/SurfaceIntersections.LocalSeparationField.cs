// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the rational residual and contraction proof in ssi/src/taylor.rs::local_field.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

// Distance is measured in model units. Derivative errors are per unit of the first Bézier cell.
internal sealed record SplineLocalSeparationField(SplineSeparationSeries Series, double DistanceError,
    double GradientError, double HessianError, double TargetParameterError);

public static partial class SurfaceIntersections
{
    internal static bool TryCertifySplineSeparationField(BSplineSurface first, BSplineSurface second, Bounds2d window,
        Vector3d direction, Point2d secondSeed, double distanceSeed, int order,
        [NotNullWhen(true)] out SplineLocalSeparationField? field, bool includeTargetCell = false)
    {
        field = null;
        if (order is < 1 or > 8 || !direction.TryNormalizeDirection(out var unit) ||
            !SplineIntersectionBezierPiece.IsClampedBezierCell(first) || !SplineIntersectionBezierPiece.IsClampedBezierCell(second) ||
            !LocalFieldDegreesFit(first, second, order) ||
            !TryBuildSplineSeparationSeries(first, second, window, direction, secondSeed, distanceSeed, order, out var series))
            return false;
        try
        {
            return new LocalSeparationCertificate(first, second, window, unit, series).TryProve(includeTargetCell, out field);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool LocalFieldDegreesFit(BSplineSurface a, BSplineSurface b, int order)
    {
        const int max = BernsteinSurfacePolynomial.MaximumDegree;
        var composed = order * (b.DegreeU + b.DegreeV + 1);
        return composed + Math.Max(a.DegreeU, a.DegreeV) <= max && 4 * Math.Max(b.DegreeU, b.DegreeV) <= max;
    }

    private sealed partial class LocalSeparationCertificate(
        BSplineSurface first, BSplineSurface second, Bounds2d window, Vector3d direction, SplineSeparationSeries series)
    {
        private const double Epsilon = 2.220446049250313e-16;

        internal bool TryProve(bool includeTargetCell, [NotNullWhen(true)] out SplineLocalSeparationField? result)
        {
            result = null;
            var domain = first.ActiveSurfaceBounds;
            var local = new Bounds2d((window.Min.X - domain.Min.X) / domain.Width, (window.Min.Y - domain.Min.Y) / domain.Height,
                (window.Max.X - domain.Min.X) / domain.Width, (window.Max.Y - domain.Min.Y) / domain.Height);
            if (!UsableWindow(local))
                return false;
            var anchor = first.ControlPoints[0];
            var a = Restrict(ReadNet(first, anchor), local);
            var b = ReadNet(second, anchor);
            if (!TryMakeResidual(a, b, out var numerators, out var denominator, out var residual, out var rounding))
                return false;

            var target = second.ActiveSurfaceBounds;
            var center = new Point2d(target.U.Evaluate(series.SecondU.Evaluate(.5, .5)), target.V.Evaluate(series.SecondV.Evaluate(.5, .5)));
            if (!TryReadTraceJet(second, center, allowContinuation: true, out var bJet, requireNormal: false))
                return false;
            var du = bJet.U.Scale(target.Width);
            var dv = bJet.V.Scale(target.Height);
            Span<Vector3d> inverse = stackalloc Vector3d[3];
            if (!TryReadDirectionalInverse(du, dv, direction, inverse))
                return false;
            var correction = AbsProduct(inverse, residual);
            var push = correction.MaximumMagnitude;
            var (uMin, uMax) = series.SecondU.CoefficientBounds;
            var (vMin, vMax) = series.SecondV.CoefficientBounds;
            var radius = 2 * push + 1e-300;
            for (var attempt = 0; attempt < 8; attempt++)
            {
                var reach = new Bounds2d(uMin - radius, vMin - radius, uMax + radius, vMax + radius);
                // A cell search also rules out any competing directional root inside the target cell.
                if (includeTargetCell)
                    reach = reach.Union(new(0, 0, 1, 1));
                if (!UsableWindow(reach))
                    return false;
                var chart = Restrict(b, reach);
                if (!TryDerivativeSpread(chart, SurfaceParameterAxis.U, reach.Width, du, out var offU) ||
                    !TryDerivativeSpread(chart, SurfaceParameterAxis.V, reach.Height, dv, out var offV))
                    return false;
                var variation = AbsProduct(inverse, offU.Add(offV));
                var contraction = variation.MaximumMagnitude;
                if (!(contraction < 1))
                    return false;
                var proved = push / (1 - contraction);
                if (proved <= radius)
                {
                    var l = series.Distance;
                    var band = correction.Z + variation.Z * proved + CoefficientRoundoff(l);
                    var inverseNorm = AbsProduct(inverse, new(1, 1, 1)).MaximumMagnitude / (1 - contraction);
                    if (!TryDerivativeBands(chart, reach, numerators, denominator, series, local, inverseNorm, proved, rounding,
                        out var gradient, out var hessian) || !double.IsFinite(band))
                        return false;
                    result = new(series, band, gradient, hessian, proved);
                    return true;
                }
                radius = 2 * proved;
            }
            return false;
        }

        private bool TryMakeResidual(BernsteinSurfacePolynomial[] a, BernsteinSurfacePolynomial[] b,
            out BernsteinSurfacePolynomial[] numerators, out BernsteinSurfacePolynomial denominator, out Vector3d residual,
            out double rounding)
        {
            var uv = Compose(b, series.SecondU, series.SecondV);
            var wa = a[3];
            var wb = uv[3];
            denominator = wa.Multiply(wb);
            var floor = denominator.CoefficientBounds.Minimum;
            numerators = new BernsteinSurfacePolynomial[3];
            residual = default;
            rounding = 0;
            if (!(floor > 0))
                return false;
            var displacement = series.Distance.Multiply(denominator);
            Span<double> errors = stackalloc double[3];
            ReadOnlySpan<double> components = [direction.X, direction.Y, direction.Z];
            for (var i = 0; i < 3; i++)
            {
                var fromB = uv[i].Multiply(wa).ElevateDegree(displacement.DegreeU, displacement.DegreeV);
                var fromA = a[i].Multiply(wb).ElevateDegree(displacement.DegreeU, displacement.DegreeV);
                var component = components[i];
                var numerator = fromB.Subtract(fromA).AddScaled(displacement, -component);
                var roundoff = 4 * Epsilon * (displacement.DegreeU + displacement.DegreeV) *
                    (fromB.MaximumAbsoluteCoefficient + fromA.MaximumAbsoluteCoefficient +
                        Math.Abs(component) * displacement.MaximumAbsoluteCoefficient);
                numerators[i] = numerator;
                errors[i] = (numerator.MaximumAbsoluteCoefficient + roundoff) / floor;
                rounding = Math.Max(rounding, roundoff / floor);
            }
            residual = new(errors[0], errors[1], errors[2]);
            return residual.IsFinite;
        }

        private static bool TryDerivativeSpread(BernsteinSurfacePolynomial[] net, SurfaceParameterAxis axis,
            double width, Vector3d atCenter, out Vector3d spread)
        {
            spread = default;
            var w = net[3];
            var wx = w.Differentiate(axis);
            var w2 = w.Multiply(w);
            var floor = w2.CoefficientBounds.Minimum;
            if (!(floor > 0))
                return false;
            Span<double> values = stackalloc double[3];
            ReadOnlySpan<double> center = [atCenter.X, atCenter.Y, atCenter.Z];
            for (var i = 0; i < 3; i++)
            {
                var numerator = net[i].Differentiate(axis).Multiply(w).Subtract(net[i].Multiply(wx)).Scale(1 / width);
                values[i] = numerator.AddScaled(w2, -center[i]).MaximumAbsoluteCoefficient / floor;
            }
            spread = new(values[0], values[1], values[2]);
            return spread.IsFinite;
        }

        private static Vector3d AbsProduct(ReadOnlySpan<Vector3d> matrix, Vector3d vector) =>
            new(AbsDot(matrix[0], vector), AbsDot(matrix[1], vector), AbsDot(matrix[2], vector));

        private static double AbsDot(Vector3d row, Vector3d vector) =>
            Math.Abs(row.X) * vector.X + Math.Abs(row.Y) * vector.Y + Math.Abs(row.Z) * vector.Z;

        private static double CoefficientRoundoff(BernsteinSurfacePolynomial p) =>
            4 * Epsilon * (p.DegreeU + p.DegreeV) * p.MaximumAbsoluteCoefficient;

        private static bool UsableWindow(Bounds2d box) =>
            box.Min.IsFinite && box.Max.IsFinite && box.Width > 0 && box.Height > 0 &&
            double.IsFinite(box.Width + box.Height) && double.IsFinite(1 / box.Width + 1 / box.Height);
    }
}
