// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the span-local derivative control nets described in SolidCore's curve_surface_gap.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceCertification
{
    private static bool TryReadPolynomialGapJet(BSplineSurface surface, RoundedInterval u, RoundedInterval v,
        int spanU, int spanV, int order, out GapSurfaceJet jet)
    {
        var position = ReadPolynomialPartial(surface, u, v, spanU, spanV, 0, 0);
        var du = order >= 1 ? ReadPolynomialPartial(surface, u, v, spanU, spanV, 1, 0) : default;
        var dv = order >= 1 ? ReadPolynomialPartial(surface, u, v, spanU, spanV, 0, 1) : default;
        var duu = order == 2 ? ReadPolynomialPartial(surface, u, v, spanU, spanV, 2, 0) : default;
        var duv = order == 2 ? ReadPolynomialPartial(surface, u, v, spanU, spanV, 1, 1) : default;
        var dvv = order == 2 ? ReadPolynomialPartial(surface, u, v, spanU, spanV, 0, 2) : default;
        jet = new(position, du, dv, duu, duv, dvv);
        return jet.IsFinite;
    }

    private static RoundedVector3d ReadPolynomialPartial(BSplineSurface surface, RoundedInterval u, RoundedInterval v,
        int spanU, int spanV, int countDu, int countDv)
    {
        var degreeU = surface.DegreeU;
        var degreeV = surface.DegreeV;
        if (degreeU < countDu || degreeV < countDv)
            return default;
        var firstU = spanU - degreeU;
        var firstV = spanV - degreeV;
        var stride = degreeV + 1;
        var length = (degreeU + 1) * stride;
        Span<RoundedVector3d> active = length <= 36 ? stackalloc RoundedVector3d[length] : new RoundedVector3d[length];
        for (var i = 0; i <= degreeU; i++)
        for (var j = 0; j <= degreeV; j++)
            active[i * stride + j] = new(surface.ControlPoints[(firstU + i) * surface.ControlPointCountV + firstV + j]);

        // Form the derivative coefficients before any interval evaluation.
        // Differencing separately widened evaluations would lose affine cancellations.
        for (var step = 1; step <= countDu; step++)
        for (var i = 0; i <= degreeU - step; i++)
        {
            var width = ((RoundedInterval)surface.KnotsU[firstU + i + degreeU + 1])
                .TightSubtract(surface.KnotsU[firstU + i + step]);
            var factor = ((RoundedInterval)(degreeU + 1 - step)).TightDivide(width);
            for (var j = 0; j <= degreeV; j++)
                active[i * stride + j] = DifferenceControl(active[(i + 1) * stride + j], active[i * stride + j], factor);
        }
        for (var step = 1; step <= countDv; step++)
        for (var j = 0; j <= degreeV - step; j++)
        {
            var width = ((RoundedInterval)surface.KnotsV[firstV + j + degreeV + 1])
                .TightSubtract(surface.KnotsV[firstV + j + step]);
            var factor = ((RoundedInterval)(degreeV + 1 - step)).TightDivide(width);
            for (var i = 0; i <= degreeU - countDu; i++)
                active[i * stride + j] = DifferenceControl(active[i * stride + j + 1], active[i * stride + j], factor);
        }

        var countU = degreeU + 1 - countDu;
        var countV = degreeV + 1 - countDv;
        Span<RoundedVector3d> column = countU <= 16 ? stackalloc RoundedVector3d[countU] : new RoundedVector3d[countU];
        for (var j = 0; j < countV; j++)
        {
            for (var i = 0; i < countU; i++)
                column[i] = active[i * stride + j];
            active[j] = ReducePolynomial(column, surface.KnotsU, firstU, degreeU, countDu, u);
        }
        return ReducePolynomial(active[..countV], surface.KnotsV, firstV, degreeV, countDv, v);
    }

    private static RoundedVector3d DifferenceControl(RoundedVector3d a, RoundedVector3d b, RoundedInterval factor) =>
        new(a.X.TightSubtract(b.X).TightMultiply(factor), a.Y.TightSubtract(b.Y).TightMultiply(factor),
            a.Z.TightSubtract(b.Z).TightMultiply(factor));

    private static RoundedVector3d ReducePolynomial(Span<RoundedVector3d> controls, ReadOnlySpan<double> knots,
        int first, int degree, int order, RoundedInterval parameter)
    {
        for (var level = 1; level < controls.Length; level++)
        for (var i = controls.Length - 1; i >= level; i--)
        {
            var lower = knots[first + i + order];
            var upper = knots[first + i + degree + 1 - level];
            // Anchor at the nearer end so a small offset does not inherit rounding from the full span.
            var reverse = parameter.Low > double.Lerp(lower, upper, .5);
            var distance = reverse ? ((RoundedInterval)upper).TightSubtract(parameter) : parameter.TightSubtract(lower);
            var alpha = distance.TightDivide(((RoundedInterval)upper).TightSubtract(lower));
            alpha = new(Math.Max(0, alpha.Low), Math.Min(1, alpha.High));
            var a = controls[reverse ? i : i - 1];
            var b = controls[reverse ? i - 1 : i];
            controls[i] = new(Blend(a.X, b.X, alpha), Blend(a.Y, b.Y, alpha), Blend(a.Z, b.Z, alpha));
        }
        return controls[^1];

        static RoundedInterval Blend(RoundedInterval a, RoundedInterval b, RoundedInterval alpha)
        {
            if (alpha == default || a == b)
                return a;
            if (alpha == (RoundedInterval)1)
                return b;
            var value = a.TightAdd(alpha.TightMultiply(b.TightSubtract(a)));
            return new(Math.Max(value.Low, Math.Min(a.Low, b.Low)), Math.Min(value.High, Math.Max(a.High, b.High)));
        }
    }
}
