// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts polynomial_piece and cell_quotient in query/curve_surface_gap/polynomial_pieces.rs.

namespace TedToolkit.Geometry;

internal static class TrimPiecePolynomialBound
{
    private const int MaximumComposedDegree = 24;
    private const int MaximumCells = 4;
    private static readonly RoundedPolynomial UnitWeight = RoundedPolynomial.FromConstant(1);

    internal static bool TryBound(BSplineCurve curve, ParameterInterval curveRange, ICurve3d trim, ParameterInterval trimRange,
        BSplineSurface target, RoundedInterval u, RoundedInterval v, out double bound)
    {
        bound = 0;
        var trimDegree = trim is BSplineCurve spline ? spline.Degree : ((HomogeneousBSplineCurve)trim).Degree;
        var surfaceDegree = target.DegreeU + target.DegreeV;
        if ((long)surfaceDegree * trimDegree + curve.Degree > MaximumComposedDegree ||
            !TryReadCurve(trim, trimRange, default, out var parameters, out var trimMinimumWeight))
            return false;

        Span<int> spansU = stackalloc int[MaximumCells];
        Span<int> spansV = stackalloc int[MaximumCells];
        var countU = ReadSurfaceSpans(target.KnotsU, target.DegreeU, u, spansU);
        var countV = ReadSurfaceSpans(target.KnotsV, target.DegreeV, v, spansV);
        if (countU == 0 || countV == 0 || countU * countV > MaximumCells)
            return false;

        var origin = curve.ControlPoints[0];
        if (!TryReadCurve(curve, curveRange, origin, out var spatial, out var spatialMinimumWeight))
            return false;
        var unit = new RoundedInterval(-1, 1);
        var linear = parameters.X.IsLinear && parameters.Y.IsLinear && parameters.W.IsLinear;
        var polynomialSurfaceWeight = target.Weights.IsEmpty ? parameters.W.Power(surfaceDegree) : default;
        var trimWeightScale = (RoundedInterval)1;
        for (var degree = 0; degree < surfaceDegree; degree++)
            trimWeightScale = trimWeightScale.TightMultiply(trimMinimumWeight);
        var visitedCell = false;
        foreach (var spanU in spansU[..countU])
        foreach (var spanV in spansV[..countV])
        {
            var part = unit;
            if (linear && (!ClipToCell(parameters.X, parameters.W, target.KnotsU, spanU, ref part) ||
                           !ClipToCell(parameters.Y, parameters.W, target.KnotsV, spanV, ref part)))
                continue;

            var lifted = ReadSurfaceCell(target, parameters, spanU, spanV, origin, out var cellMinimumWeight);
            if (target.Weights.IsEmpty)
                lifted = lifted with { W = polynomialSurfaceWeight };
            // The nonnegative basis functions sum to one on each selected span or cell.
            // Even when interval evaluation loses the sign, their minimum weights bound the denominator.
            var byControls = trimWeightScale.TightMultiply(cellMinimumWeight).TightMultiply(spatialMinimumWeight).Low;
            var byPolynomials = spatial.W.Enclose(part).TightMultiply(lifted.W.Enclose(part)).Low;
            var weight = Math.Max(byControls, byPolynomials);
            if (!(weight > 0 && double.IsFinite(weight)))
                return false;

            // Subtract the homogeneous numerators before taking their intervals. Corresponding
            // terms can cancel even when bounding the two points separately gives a wide box.
            var difference = new RoundedVector3d(
                (spatial.X * lifted.W - lifted.X * spatial.W).Enclose(part),
                (spatial.Y * lifted.W - lifted.Y * spatial.W).Enclose(part),
                (spatial.Z * lifted.W - lifted.Z * spatial.W).Enclose(part));
            var upper = difference.ScaledLength().TightDivide(weight).High;
            if (!double.IsFinite(upper))
                return false;
            bound = Math.Max(bound, upper);
            visitedCell = true;
        }
        return visitedCell;
    }

    private static bool TryReadCurve(ICurve3d source, ParameterInterval range, Point3d origin, out PolynomialPoint curve,
        out double minimumWeight)
    {
        curve = default;
        minimumWeight = double.PositiveInfinity;
        var spline = source as BSplineCurve;
        var homogeneous = source as HomogeneousBSplineCurve;
        var knots = spline is not null ? spline.Knots : homogeneous!.Knots;
        var degree = spline?.Degree ?? homogeneous!.Degree;
        var span = SplineBasis.FindSpan(knots, degree, range.Min);
        if (!(knots[span] <= range.Min && range.Max <= knots[span + 1]))
            return false;

        // With delta in [-1, 1] each affine argument maps onto its requested interval.
        var parameter = RoundedPolynomial.Between(range.Min, range.Max);
        var basis = ReadHomogeneousBasis(knots, span, degree, parameter, UnitWeight);
        var first = span - degree;
        var weights = spline is not null ? spline.Weights : default;
        for (var i = 0; i <= degree; i++)
        {
            var index = first + i;
            if (spline is not null)
            {
                var weight = weights.IsEmpty ? 1 : weights[index];
                minimumWeight = Math.Min(minimumWeight, weight);
                curve = curve.AddControl(spline.ControlPoints[index], weight, origin, basis[i]);
            }
            else
            {
                var point = homogeneous!.ControlPoints[index];
                if (!(point.Weight > 0))
                    return false;
                minimumWeight = Math.Min(minimumWeight, point.Weight);
                curve = curve.AddNumerator(point.Numerator, point.Weight, basis[i]);
            }
        }
        if (spline is not null && weights.IsEmpty)
            curve = curve with { W = UnitWeight };
        return true;
    }

    private static PolynomialPoint ReadSurfaceCell(BSplineSurface surface, PolynomialPoint uv, int spanU, int spanV,
        Point3d origin, out double minimumWeight)
    {
        var u = ReadHomogeneousBasis(surface.KnotsU, spanU, surface.DegreeU, uv.X, uv.W);
        var v = ReadHomogeneousBasis(surface.KnotsV, spanV, surface.DegreeV, uv.Y, uv.W);
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        minimumWeight = double.PositiveInfinity;
        var result = default(PolynomialPoint);
        for (var i = 0; i < u.Length; i++)
        {
            var row = (spanU - surface.DegreeU + i) * surface.ControlPointCountV;
            for (var j = 0; j < v.Length; j++)
            {
                var index = row + spanV - surface.DegreeV + j;
                var weight = weights.IsEmpty ? 1 : weights[index];
                minimumWeight = Math.Min(minimumWeight, weight);
                result = result.AddControl(points[index], weight, origin, u[i] * v[j]);
            }
        }
        return result;
    }

    private static RoundedPolynomial[] ReadHomogeneousBasis(ReadOnlySpan<double> knots, int span, int degree,
        RoundedPolynomial parameter, RoundedPolynomial weight)
    {
        var basis = new RoundedPolynomial[degree + 1];
        basis[0] = UnitWeight;
        // Cox–de Boor with each parameter difference multiplied through by W. Each level
        // contributes one W, giving the homogeneous basis needed for tensor composition.
        var left = new RoundedPolynomial[degree + 1];
        var right = new RoundedPolynomial[degree + 1];
        for (var d = 1; d <= degree; d++)
        {
            left[d] = parameter - weight.Scale(knots[span + 1 - d]);
            right[d] = weight.Scale(knots[span + d]) - parameter;
            var saved = default(RoundedPolynomial);
            for (var i = 0; i < d; i++)
            {
                var width = ((RoundedInterval)knots[span + i + 1]).TightSubtract(knots[span + i + 1 - d]);
                var part = basis[i].Scale(((RoundedInterval)1).TightDivide(width));
                basis[i] = saved + right[i + 1] * part;
                saved = left[d - i] * part;
            }
            basis[d] = saved;
        }
        return basis;
    }

    private static int ReadSurfaceSpans(ReadOnlySpan<double> knots, int degree, RoundedInterval range, Span<int> spans)
    {
        var first = SplineBasis.FindSpan(knots, degree, range.Low, SplineKnotSide.Left);
        var last = SplineBasis.FindSpan(knots, degree, range.High, SplineKnotSide.Right);
        var count = 0;
        for (var i = first; i <= last; i++)
        {
            if (knots[i] == knots[i + 1])
                continue;
            if (count == spans.Length)
                return 0;
            spans[count++] = i;
        }
        return count;
    }

    private static bool ClipToCell(RoundedPolynomial coordinate, RoundedPolynomial weight,
        ReadOnlySpan<double> knots, int span, ref RoundedInterval part) =>
        RestrictNonNegative(coordinate - weight.Scale(knots[span]), ref part) &&
        RestrictNonNegative(weight.Scale(knots[span + 1]) - coordinate, ref part);

    private static bool RestrictNonNegative(RoundedPolynomial polynomial, ref RoundedInterval part)
    {
        if (polynomial.Enclose(part).High < 0)
            return false;
        var root = ((RoundedInterval)0).TightSubtract(polynomial.Constant).TightDivide(polynomial.Linear);
        if (!root.IsFinite)
            return true;
        part = polynomial.Linear.Low > 0
            ? new(Math.Max(part.Low, root.Low), part.High)
            : new(part.Low, Math.Min(part.High, root.High));
        return part.Low <= part.High;
    }

    private readonly record struct PolynomialPoint(RoundedPolynomial X, RoundedPolynomial Y, RoundedPolynomial Z, RoundedPolynomial W)
    {
        internal PolynomialPoint AddControl(Point3d point, double weight, Point3d origin, RoundedPolynomial basis)
        {
            var scaled = basis.Scale(weight);
            return new(X + scaled.Scale(((RoundedInterval)point.X).TightSubtract(origin.X)),
                Y + scaled.Scale(((RoundedInterval)point.Y).TightSubtract(origin.Y)),
                Z + scaled.Scale(((RoundedInterval)point.Z).TightSubtract(origin.Z)), W + scaled);
        }

        internal PolynomialPoint AddNumerator(Vector3d numerator, double weight, RoundedPolynomial basis) =>
            new(X + basis.Scale(numerator.X), Y + basis.Scale(numerator.Y), Z + basis.Scale(numerator.Z), W + basis.Scale(weight));
    }
}
