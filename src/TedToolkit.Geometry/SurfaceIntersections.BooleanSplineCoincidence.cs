// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the structural affine-map proof and bounded Boolean question in surface/bspline_coincide.rs.

using System.Numerics;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private const int BooleanSplineCoincidenceWork = 16_384;

    internal readonly record struct BooleanSplineAffineMap(bool Swap, bool ReverseU, bool ReverseV);
    internal readonly record struct BooleanSplineAffineProof(BooleanSplineAffineMap? Map, int WorkSpent);

    // Bounded same-knot structural proof only. An affine change of knots preserves the tensor
    // basis, and a common scale of all positive rational weights preserves the rational surface.
    // Exact dyadic integer comparisons avoid a false identity from rounded reparameterization.
    // The structural search charges each corner, knot, and pole comparison across all maps.
    // It does not construct the common-grid Bézier decomposition of a different-knot pair.
    // An unresolved result leaves the ordinary tolerant face-pair path available.
    internal static BooleanSplineAffineProof CertifyBooleanAffineSplineCharts(BSplineSurface first, BSplineSurface second,
        CancellationToken cancellationToken = default, int workLimit = BooleanSplineCoincidenceWork)
    {
        cancellationToken.ThrowIfCancellationRequested();
        ArgumentOutOfRangeException.ThrowIfNegative(workLimit);
        var spent = 0;
        var canReadCorners = IsClamped(first.KnotsU, first.DegreeU) && IsClamped(first.KnotsV, first.DegreeV) &&
            IsClamped(second.KnotsU, second.DegreeU) && IsClamped(second.KnotsV, second.DegreeV);
        for (var orientation = 0; orientation < 8 && spent < workLimit; orientation++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var map = new BooleanSplineAffineMap((orientation & 4) != 0, (orientation & 1) != 0, (orientation & 2) != 0);
            if (first.DegreeU != (map.Swap ? second.DegreeV : second.DegreeU) ||
                first.DegreeV != (map.Swap ? second.DegreeU : second.DegreeV) ||
                first.ControlPointCountU != (map.Swap ? second.ControlPointCountV : second.ControlPointCountU) ||
                first.ControlPointCountV != (map.Swap ? second.ControlPointCountU : second.ControlPointCountV))
                continue;

            // At a clamped tensor corner its raw Cartesian control is the exact point.
            // A near-identical but independently built loft can be disproved here,
            // including a net with more than the old 256-knot witness limit.
            if (canReadCorners && !SameCorners(map))
                continue;

            var domainA = first.ActiveSurfaceBounds;
            var domainB = second.ActiveSurfaceBounds;
            if (!SameKnots(first.KnotsU, domainA.U, map.Swap ? second.KnotsV : second.KnotsU,
                    map.Swap ? domainB.V : domainB.U, map.ReverseU) ||
                !SameKnots(first.KnotsV, domainA.V, map.Swap ? second.KnotsU : second.KnotsV,
                    map.Swap ? domainB.U : domainB.V, map.ReverseV))
                continue;
            if (SameControls(map))
                return new(map, spent);
        }
        return new(null, spent);

        bool SameCorners(BooleanSplineAffineMap map)
        {
            foreach (var u in new[] { 0, first.ControlPointCountU - 1 })
                foreach (var v in new[] { 0, first.ControlPointCountV - 1 })
                {
                    if (!Take() || first.ControlPoints[u * first.ControlPointCountV + v] !=
                        second.ControlPoints[ReadSecondIndex(u, v, map)])
                        return false;
                }
            return true;
        }

        bool SameKnots(ReadOnlySpan<double> a, ParameterInterval domainA, ReadOnlySpan<double> b,
            ParameterInterval domainB, bool reverse)
        {
            var aStart = ExactInteger(domainA.Min);
            var bStart = ExactInteger(domainB.Min);
            var aWidth = ExactInteger(domainA.Max) - aStart;
            var bWidth = ExactInteger(domainB.Max) - bStart;
            if (a.Length != b.Length || aWidth <= 0 || bWidth <= 0)
                return false;
            for (var i = 0; i < a.Length; i++)
            {
                if (!Take())
                    return false;
                var offsetA = ExactInteger(a[i]) - aStart;
                var offsetB = reverse ? bStart + bWidth - ExactInteger(b[^(i + 1)]) : ExactInteger(b[i]) - bStart;
                if (offsetA * bWidth != offsetB * aWidth)
                    return false;
            }
            return true;
        }

        bool SameControls(BooleanSplineAffineMap map)
        {
            var bReference = ReadSecondIndex(0, 0, map);
            var aScale = ReadWeight(first, 0);
            var bScale = ReadWeight(second, bReference);
            for (var u = 0; u < first.ControlPointCountU; u++)
                for (var v = 0; v < first.ControlPointCountV; v++)
                {
                    if (!Take())
                        return false;
                    var aIndex = u * first.ControlPointCountV + v;
                    var bIndex = ReadSecondIndex(u, v, map);
                    if (first.ControlPoints[aIndex] != second.ControlPoints[bIndex])
                        return false;
                    var aWeight = ReadWeight(first, aIndex);
                    var bWeight = ReadWeight(second, bIndex);
                    if (aScale == bScale && aWeight == bWeight)
                        continue;
                    if (ExactInteger(aWeight) * ExactInteger(bScale) != ExactInteger(bWeight) * ExactInteger(aScale))
                        return false;
                }
            return true;
        }

        int ReadSecondIndex(int u, int v, BooleanSplineAffineMap map)
        {
            if (map.ReverseU)
                u = first.ControlPointCountU - 1 - u;
            if (map.ReverseV)
                v = first.ControlPointCountV - 1 - v;
            return map.Swap ? v * second.ControlPointCountV + u : u * second.ControlPointCountV + v;
        }

        bool Take()
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (spent == workLimit)
                return false;
            spent++;
            return true;
        }

        static bool IsClamped(ReadOnlySpan<double> knots, int degree) =>
            knots[0] == knots[degree] && knots[^1] == knots[^(degree + 1)];

        static double ReadWeight(BSplineSurface surface, int index) => surface.Weights.IsEmpty ? 1 : surface.Weights[index];

        // Every finite binary64 is an integer multiple of 2^-1074. Ratios of
        // differences and weight products are therefore equal by integer arithmetic.
        static BigInteger ExactInteger(double value)
        {
            var bits = BitConverter.DoubleToUInt64Bits(value);
            var exponent = (int)((bits >> 52) & 0x7ff);
            var fraction = bits & 0x000f_ffff_ffff_ffffUL;
            BigInteger magnitude = exponent == 0 ? fraction : (BigInteger)(fraction | (1UL << 52)) << (exponent - 1);
            return (bits >> 63) == 0 ? magnitude : -magnitude;
        }
    }

    internal static CoincidentSplineTrimCharts? ReadBooleanAffineSplineTrimCharts(BSplineSurface first, BSplineSurface second,
        CancellationToken cancellationToken)
    {
        var proof = CertifyBooleanAffineSplineCharts(first, second, cancellationToken);
        var map = proof.Map ?? CertifyBooleanCommonGrid(first, second, cancellationToken).Map;
        return map is { } exact ? SplinePairSection.ReadBooleanAffineTrimCharts(first, second, exact) : null;
    }

    private sealed partial class SplinePairSection
    {
        internal static CoincidentSplineTrimCharts ReadBooleanAffineTrimCharts(BSplineSurface first, BSplineSurface second,
            BooleanSplineAffineMap map)
        {
            var a = new SplineChartMap(first.ActiveSurfaceBounds, false, false, false);
            var b = new SplineChartMap(second.ActiveSurfaceBounds, map.Swap, map.ReverseU, map.ReverseV);
            return CoincidentSplineTrimCharts.ForWholeCurves(uv => MapTrim(uv, a, b), uv => MapTrim(uv, b, a));
        }
    }
}
