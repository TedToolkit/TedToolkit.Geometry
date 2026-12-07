// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline subdivision and tree assembly in surface/surface_cache/p1.rs, p2.rs, and p3.rs.

namespace TedToolkit.Geometry;

/// <summary>Controls refinement of a spatial hierarchy of exact spline patches.</summary>
/// <param name="ChordHeightTolerance">The model-space thickness limit for patch control nets.</param>
/// <param name="TurningAngleTolerance">The directional control polygon turning limit in radians.</param>
/// <param name="MaximumAspectRatio">The upper limit on the ratio of the two spatial side lengths.</param>
/// <param name="MaximumSideLength">The upper limit on the Euclidean norm of the two maximum spatial side lengths.</param>
/// <param name="MinimumSideLength">Stops refinement when both minimum spatial side lengths are at or below this limit.</param>
/// <param name="MinimumParameterRatio">The minimum patch-to-original UV side fraction. Zero uses 0.001.</param>
/// <remarks>Zero disables the corresponding geometric test.</remarks>
public readonly record struct SurfaceSubdivisionOptions(double ChordHeightTolerance = 0, double TurningAngleTolerance = 0,
    double MaximumAspectRatio = 0, double MaximumSideLength = 0, double MinimumSideLength = 0,
    double MinimumParameterRatio = 0);

public sealed partial class BSplineSurface
{
    private const double SubdivisionZonePadding = 1e-5;
    private const int MaximumSubdivisionDepth = 512;

    /// <summary>Builds an owned spatial tree of Bézier patches covering an active UV rectangle.</summary>
    /// <param name="options">The geometric refinement controls.</param>
    /// <param name="domain">A positive-area active rectangle, or null to cover the entire surface.</param>
    /// <param name="cancellationToken">Cancels subdivision or tree assembly.</param>
    /// <returns>The tree, with its source surface recorded as the owner.</returns>
    /// <remarks>The first generation follows the nonzero knot spans. Refined children preserve the
    /// original U and V parameters. Patch boxes include the kernel zone padding. The minimum UV ratio
    /// can stop refinement before a geometric tolerance is reached.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle or a refinement control is invalid.</exception>
    /// <exception cref="ArithmeticException">The required tree or a patch cannot be represented within the work or numeric limits.</exception>
    /// <exception cref="OperationCanceledException">The cancellation token was canceled.</exception>
    public SpatialTree<SurfaceSubdivisionData> CreateSubdivisionTree(SurfaceSubdivisionOptions options = default,
        Bounds2d? domain = null, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var rectangle = ValidateActiveDomain(domain, nameof(domain));
        if (!(rectangle.Width > 0 && rectangle.Height > 0 && double.IsFinite(rectangle.Width) && double.IsFinite(rectangle.Height)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        ValidateSubdivisionOptions(options);

        var uSpans = ReadSpans(KnotsU, DegreeU, rectangle.U);
        var vSpans = ReadSpans(KnotsV, DegreeV, rectangle.V);
        var capacity = Environment.Is64BitProcess ? 1 << 22 : 1 << 20;
        var count = (long)uSpans.Length * vSpans.Length;
        if (count > (capacity + 1) / 2)
            throw new ArithmeticException("The first generation exceeds the subdivision tree node limit.");
        var remainingSplits = (capacity - (int)(2 * count - 1)) / 2;
        var first = new SpatialTreeNode<SurfaceSubdivisionData>[(int)count];
        var at = 0;
        foreach (var (u, _) in uSpans)
        foreach (var (v, _) in vSpans)
        {
            cancellationToken.ThrowIfCancellationRequested();
            first[at++] = CreatePatch(Extract(new(u, v)), null, 0);
        }

        var root = CombineSubdivisionPatches(first, uSpans.Length, vSpans.Length, cancellationToken);
        var tree = SpatialTree<SurfaceSubdivisionData>.FromHierarchy(root);
        tree.Owner = this;
        return tree;

        SpatialTreeNode<SurfaceSubdivisionData> CreatePatch(BSplineSurface patch, PseudoBox3d? hint, int depth)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var uv = patch.ActiveSurfaceBounds;
            var oriented = patch.GetControlNetOrientedBounds(hint, SubdivisionZonePadding);
            var split = patch.SelectSubdivisionAxis(oriented, rectangle, options);
            var data = new BezierSurfaceSubdivisionData(uv, oriented, patch.GetNormalDirectionBounds(), split);
            if (split == SurfaceSplitAxis.None)
                return new(patch.GetControlNetBounds(SubdivisionZonePadding), data);
            if (remainingSplits == 0 || depth >= MaximumSubdivisionDepth)
                throw new ArithmeticException("Refinement exceeds the subdivision tree limits.");

            remainingSplits--;
            var halves = split == SurfaceSplitAxis.U ? patch.SplitU(double.Lerp(uv.Min.X, uv.Max.X, .5)) :
                patch.SplitV(double.Lerp(uv.Min.Y, uv.Max.Y, .5));
            var lower = CreatePatch(halves.Lower, oriented, depth + 1);
            var upper = CreatePatch(halves.Upper, oriented, depth + 1);
            return SpatialTreeNode<SurfaceSubdivisionData>.Join(lower, upper, data: data);
        }
    }

    private SurfaceSplitAxis SelectSubdivisionAxis(PseudoBox3d oriented, Bounds2d fullDomain, SurfaceSubdivisionOptions options)
    {
        var patchDomain = ActiveSurfaceBounds;
        var split = SurfaceSplitAxis.None;
        SurfaceVariationEstimate? variation = null;
        var height = oriented.Size.Z;
        if (options.ChordHeightTolerance <= 2 * SubdivisionZonePadding)
            height = Math.Max(0, height - 2 * SubdivisionZonePadding);
        if (options.ChordHeightTolerance >= 1e-6 && height > options.ChordHeightTolerance)
        {
            var estimate = ReadVariation();
            split = estimate.ChordHeightV > estimate.ChordHeightU ? SurfaceSplitAxis.V : SurfaceSplitAxis.U;
            if (estimate.ChordHeightU <= options.ChordHeightTolerance && estimate.ChordHeightV <= options.ChordHeightTolerance &&
                estimate.DiagonalChordHeight > options.ChordHeightTolerance)
            {
                var midpointU = double.Lerp(patchDomain.Min.X, patchDomain.Max.X, .5);
                var midpointV = double.Lerp(patchDomain.Min.Y, patchDomain.Max.Y, .5);
                var (_, du, dv) = EvaluateWithDerivatives(midpointU, midpointV, SplineKnotSide.Left, SplineKnotSide.Left);
                // Comparing derivative lengths scaled by square roots avoids squaring large derivatives.
                split = du.Length * Math.Sqrt(patchDomain.Width) < dv.Length * Math.Sqrt(patchDomain.Height)
                    ? SurfaceSplitAxis.V : SurfaceSplitAxis.U;
            }
        }

        if (split == SurfaceSplitAxis.None && options.TurningAngleTolerance >= SurfaceEffectiveZero * Math.PI / 180)
        {
            var estimate = ReadVariation();
            if (estimate.TurningAngleURadians > 3 * Math.PI || estimate.TurningAngleVRadians > 3 * Math.PI)
            {
                estimate = EstimateSurfaceVariation();
                variation = estimate;
            }
            if (Math.Max(estimate.TurningAngleURadians, estimate.TurningAngleVRadians) > options.TurningAngleTolerance)
                split = estimate.TurningAngleVRadians > estimate.TurningAngleURadians ? SurfaceSplitAxis.V : SurfaceSplitAxis.U;
        }

        if ((split == SurfaceSplitAxis.None && (options.MaximumSideLength > 0 || options.MaximumAspectRatio > 0)) ||
            (split != SurfaceSplitAxis.None && options.MinimumSideLength > 0))
        {
            var estimate = ReadVariation();
            var sides = MeasureSubdivisionSides(Math.Max(estimate.TurningAngleURadians, estimate.TurningAngleVRadians) <=
                options.TurningAngleTolerance);
            if (split == SurfaceSplitAxis.None &&
                (options.MaximumSideLength > 0 && double.Hypot(sides.MaxU, sides.MaxV) > options.MaximumSideLength ||
                 options.MaximumAspectRatio > 0 && sides.MaximumAspect > options.MaximumAspectRatio))
                split = sides.MaxU > sides.MaxV ? SurfaceSplitAxis.U : SurfaceSplitAxis.V;
            if (options.MinimumSideLength > 0 && sides.MinU <= options.MinimumSideLength && sides.MinV <= options.MinimumSideLength)
                split = SurfaceSplitAxis.None;
        }

        var ratio = options.MinimumParameterRatio == 0 ? .001 : options.MinimumParameterRatio;
        if (split == SurfaceSplitAxis.U && patchDomain.Width < fullDomain.Width * ratio)
            split = patchDomain.Height > fullDomain.Height / 100 ? SurfaceSplitAxis.V : SurfaceSplitAxis.None;
        else if (split == SurfaceSplitAxis.V && patchDomain.Height < fullDomain.Height * ratio)
            split = patchDomain.Width > fullDomain.Width / 100 ? SurfaceSplitAxis.U : SurfaceSplitAxis.None;

        if (split == SurfaceSplitAxis.None)
            return split;
        var range = split == SurfaceSplitAxis.U ? patchDomain.U : patchDomain.V;
        var midpoint = double.Lerp(range.Min, range.Max, .5);
        return range.Min < midpoint && midpoint < range.Max ? split : SurfaceSplitAxis.None;

        SurfaceVariationEstimate ReadVariation() => variation ??= EstimateControlNetVariation(SubdivisionZonePadding);
    }

    private (double MaxU, double MaxV, double MinU, double MinV, double MaximumAspect) MeasureSubdivisionSides(bool cornerLengths)
    {
        double minU, minV, maxU, maxV, zero;
        if (cornerLengths)
        {
            var p00 = _controlPoints[0];
            var p01 = _controlPoints[_countV - 1];
            var p10 = _controlPoints[^_countV];
            var p11 = _controlPoints[^1];
            var lowU = p10.OffsetFrom(p00).Length;
            var highU = p11.OffsetFrom(p01).Length;
            var lowV = p01.OffsetFrom(p00).Length;
            var highV = p11.OffsetFrom(p10).Length;
            (minU, maxU) = (Math.Min(lowU, highU), Math.Max(lowU, highU));
            (minV, maxV) = (Math.Min(lowV, highV), Math.Max(lowV, highV));
            zero = SurfaceEffectiveZero + SurfaceEffectiveZero * p00.MaximumMagnitude + SurfaceEffectiveZero * p11.MaximumMagnitude;
        }
        else
        {
            var domain = ActiveSurfaceBounds;
            ReadOnlySpan<double> fractions = [0, .5, 1];
            minU = minV = double.PositiveInfinity;
            maxU = maxV = 0;
            foreach (var f in fractions)
            {
                var lengthU = CreateIsoCurveAtV(double.Lerp(domain.Min.Y, domain.Max.Y, f)).ApproximateLength(8);
                var lengthV = CreateIsoCurveAtU(double.Lerp(domain.Min.X, domain.Max.X, f)).ApproximateLength(8);
                (minU, maxU) = (Math.Min(minU, lengthU), Math.Max(maxU, lengthU));
                (minV, maxV) = (Math.Min(minV, lengthV), Math.Max(maxV, lengthV));
            }
            zero = SurfaceEffectiveZero + SurfaceEffectiveZero * maxU + SurfaceEffectiveZero * maxV;
        }

        if (!double.IsFinite(maxU) || !double.IsFinite(maxV))
            throw new ArithmeticException("A patch side length exceeds double precision.");
        var aspect = Math.Max(maxV > zero ? maxU / maxV : .5, maxU > zero ? maxV / maxU : .5);
        return (maxU, maxV, minU < zero ? maxU : minU, minV < zero ? maxV : minV, aspect);
    }

    private static SpatialTreeNode<SurfaceSubdivisionData> CombineSubdivisionPatches(
        SpatialTreeNode<SurfaceSubdivisionData>[] first, int countU, int countV, CancellationToken cancellationToken)
    {
        var current = first;
        var next = new SpatialTreeNode<SurfaceSubdivisionData>[first.Length];
        while (countU > 1 || countV > 1)
        {
            var combineV = countU == 1 || countV > 1 &&
                current[0].Bounds.Union(current[1].Bounds).Size.Length <
                current[0].Bounds.Union(current[countV].Bounds).Size.Length;
            var stepU = combineV ? 1 : 2;
            var stepV = combineV ? 2 : 1;
            var at = 0;
            for (var i = 0; i < countU; i += stepU)
            for (var j = 0; j < countV; j += stepV)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var lower = current[i * countV + j];
                if (combineV ? j + 1 == countV : i + 1 == countU)
                {
                    next[at++] = lower;
                    continue;
                }
                var upper = current[combineV ? i * countV + j + 1 : (i + 1) * countV + j];
                var domain = lower.Data!.ParameterBounds.Union(upper.Data!.ParameterBounds);
                next[at++] = SpatialTreeNode<SurfaceSubdivisionData>.Join(lower, upper,
                    data: new(domain, combineV ? SurfaceSplitAxis.V : SurfaceSplitAxis.U));
            }
            countU = (countU + stepU - 1) / stepU;
            countV = (countV + stepV - 1) / stepV;
            (current, next) = (next, current);
        }
        return current[0];
    }

    private static void ValidateSubdivisionOptions(SurfaceSubdivisionOptions options)
    {
        ReadOnlySpan<double> limits = [options.ChordHeightTolerance, options.TurningAngleTolerance, options.MaximumAspectRatio,
            options.MaximumSideLength, options.MinimumSideLength, options.MinimumParameterRatio];
        foreach (var value in limits)
            if (!(value >= 0 && double.IsFinite(value)))
                throw new ArgumentOutOfRangeException(nameof(options));
        if (options.MinimumParameterRatio > 1)
            throw new ArgumentOutOfRangeException(nameof(options));
    }
}
