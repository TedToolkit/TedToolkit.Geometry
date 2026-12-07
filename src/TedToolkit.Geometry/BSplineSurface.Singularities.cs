// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::GetSingularities, FindSingularities, and IsSingularity in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private const double DefaultPoleApproximationTolerance = SurfaceNeighborhoodTolerance / 2;

    /// <summary>Finds the active boundaries classified as exact or approximate poles.</summary>
    /// <param name="approximationTolerance">The finite, nonnegative model-space tolerance for the approximate test.</param>
    /// <param name="includeNormals">Whether to evaluate a local normal at each pole midpoint.</param>
    /// <returns>
    /// The exact and approximate side masks and the pole data for both masks.
    /// The approximate mask includes the exact sides.
    /// </returns>
    /// <remarks>Poles are evaluated in minimum U, minimum V, maximum U, maximum V order.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A sampled surface value exceeds the available coordinate range.</exception>
    public (SurfaceBoundarySides ExactSides, SurfaceBoundarySides ApproximateSides, SurfacePole3d[] Poles) GetSingularities(
        double approximationTolerance = DefaultPoleApproximationTolerance, bool includeNormals = false)
    {
        ValidatePoleTolerance(approximationTolerance, nameof(approximationTolerance));
        var poles = new List<SurfacePole3d>();
        var (exact, approximate) = ScanPoleSides(approximationTolerance, poles, includeNormals);
        return (exact, approximate, poles.ToArray());
    }

    /// <summary>Finds the active boundaries that meet the scaled exact-pole tolerance.</summary>
    /// <param name="approximationTolerance">The finite, nonnegative tolerance used to identify candidates.</param>
    /// <returns>The mask of exact pole sides.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">A sampled surface value exceeds the available coordinate range.</exception>
    public SurfaceBoundarySides FindSingularities(double approximationTolerance = DefaultPoleApproximationTolerance)
    {
        ValidatePoleTolerance(approximationTolerance, nameof(approximationTolerance));
        return ScanPoleSides(approximationTolerance, null, includeNormals: false).Exact;
    }

    /// <summary>Classifies singular parameter directions from local partials and optional proximity to exact poles.</summary>
    /// <param name="u">A finite parameter in the active U domain.</param>
    /// <param name="v">A finite parameter in the active V domain.</param>
    /// <param name="distanceTolerance">The finite, nonnegative distance to an exact boundary pole in model units.</param>
    /// <param name="derivativesOnly">Whether to skip the distance check to boundary poles.</param>
    /// <returns>Neither, one, or both singular directions.</returns>
    /// <remarks>
    /// Interior knots use their right-hand spans. Parallel nonzero tangents alone do not identify
    /// a singular parameter direction. The distance check is used only when neither local partial is singular.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A sampled surface value exceeds the available coordinate range.</exception>
    public SurfaceSingularDirections ClassifySingularity(
        double u, double v, double distanceTolerance = SurfaceEffectiveZero, bool derivativesOnly = false)
    {
        ValidatePoleTolerance(distanceTolerance, nameof(distanceTolerance));
        ValidateDerivativeLocation(u, v, SplineKnotSide.Right, SplineKnotSide.Right);
        return ClassifySingularityCore(u, v, ActiveSurfaceBounds, distanceTolerance, derivativesOnly);
    }

    private (SurfaceBoundarySides Exact, SurfaceBoundarySides Approximate) ScanPoleSides(
        double approximationTolerance, List<SurfacePole3d>? poles, bool includeNormals)
    {
        var bounds = ActiveSurfaceBounds;
        var approximate = SurfaceBoundarySides.None;
        var exact = SurfaceBoundarySides.None;
        var approximationLimit = ScaledNumber.From(approximationTolerance);
        PoleScale? scale = null;
        for (var i = 0; i < 4; i++)
        {
            var side = (SurfaceBoundarySides)(1 << i);
            if (!TryClassifyPoleSide(bounds, side, approximationLimit, ref scale, out var isExact, out var midpoint))
                continue;
            approximate |= side;
            if (isExact)
                exact |= side;
            if (poles is null)
                continue;

            var parameters = ParameterOnPoleSide(bounds, side, .5);
            Vector3d? normal = null;
            if (includeNormals &&
                TryEvaluateNormalCore(parameters.X, parameters.Y, SplineKnotSide.Right, SplineKnotSide.Right, out var direction))
                normal = direction;
            poles.Add(new(side, isExact, parameters, midpoint, normal));
        }

        return (exact, approximate);
    }

    private SurfaceSingularDirections ClassifySingularityCore(
        double u, double v, Bounds2d bounds, double distanceTolerance, bool derivativesOnly)
    {
        const SplineKnotSide right = SplineKnotSide.Right;
        var point = ReadScaledSurfaceTangents(u, v, right, right, out var du, out var dv);
        var lengthU = TangentLength(du);
        var lengthV = TangentLength(dv);
        var totalU = lengthU.Multiply(ScaledNumber.From(bounds.U.Length));
        var totalV = lengthV.Multiply(ScaledNumber.From(bounds.V.Length));
        var zero = ScaledNumber.From(SurfaceEffectiveZero);
        var singularU = IsShorter(lengthU, zero);
        var singularV = IsShorter(lengthV, zero);
        var checkU = !singularU && CouldApproachPole(lengthU, totalU, totalV);
        var checkV = !singularV && CouldApproachPole(lengthV, totalV, totalU);
        if (checkU || checkV)
        {
            var (_, mixed, _) = ReadNormalSecondPartials(u, v, right, right);
            singularU |= checkU && IsShrinkingTowardPole(du, lengthU, totalU, mixed, v, bounds.V);
            singularV |= checkV && IsShrinkingTowardPole(dv, lengthV, totalV, mixed, u, bounds.U);
        }

        var result = (singularU ? SurfaceSingularDirections.U : SurfaceSingularDirections.None) |
            (singularV ? SurfaceSingularDirections.V : SurfaceSingularDirections.None);
        return result != SurfaceSingularDirections.None || derivativesOnly
            ? result
            : ClassifyNearbyPole(point, bounds, distanceTolerance);
    }

    private SurfaceSingularDirections ClassifyNearbyPole(Point3d point, Bounds2d bounds, double distanceTolerance)
    {
        PoleScale? scale = null;
        var approximationLimit = ScaledNumber.From(DefaultPoleApproximationTolerance);
        for (var i = 0; i < 4; i++)
        {
            var side = (SurfaceBoundarySides)(1 << i);
            var parameters = ParameterOnPoleSide(bounds, side, .5);
            var midpoint = EvaluateDerivativeGridCore(parameters.X, parameters.Y, new(0, 0, true),
                SplineKnotSide.Right, SplineKnotSide.Right, [], []);
            if (midpoint.OffsetFrom(point).Length > distanceTolerance)
                continue;
            if (TryClassifyPoleSide(bounds, side, approximationLimit, ref scale, out var exact, out _) && exact)
                return IsConstantPoleU(side) ? SurfaceSingularDirections.V : SurfaceSingularDirections.U;
        }

        return SurfaceSingularDirections.None;
    }

    private bool TryClassifyPoleSide(
        Bounds2d bounds, SurfaceBoundarySides side, ScaledNumber approximationLimit,
        ref PoleScale? scale, out bool exact, out Point3d midpoint)
    {
        exact = false;
        midpoint = default;
        var fixedU = IsConstantPoleU(side);
        var width = ScaledNumber.From(fixedU ? bounds.V.Length : bounds.U.Length);
        var box = Bounds3d.Empty;
        var maximumSpeed = new ScaledNumber();
        for (var i = 0; i < 5; i++)
        {
            var parameters = ParameterOnPoleSide(bounds, side, i / 4d);
            var point = ReadScaledSurfaceTangents(parameters.X, parameters.Y, SplineKnotSide.Right, SplineKnotSide.Right,
                out var du, out var dv);
            var speed = TangentLength(fixedU ? dv : du).Multiply(width);
            if (!speed.MagnitudeWithin(approximationLimit))
                return false;

            box = i == 0 ? new Bounds3d(point) : box.Include(point);
            if (i == 2)
                midpoint = point;
            if (IsShorter(maximumSpeed, speed))
                maximumSpeed = speed;
        }

        var extent = box.MaximumLength;
        if (!double.IsFinite(extent) || !ScaledNumber.From(extent).MagnitudeWithin(approximationLimit))
            return false;

        var scaledExtent = ScaledNumber.From(extent);
        // The exact limits have these lower bounds for every patch size.
        // A fully collapsed side can pass without sampling the interior.
        if (maximumSpeed.MagnitudeWithin(ScaledNumber.From(SurfaceNeighborhoodTolerance)) &&
            scaledExtent.MagnitudeWithin(ScaledNumber.From(SurfaceEffectiveZero)))
        {
            exact = true;
            return true;
        }

        scale ??= MeasurePoleScale(bounds);
        var axisSize = fixedU ? scale.Value.V : scale.Value.U;
        var extentLimit = ScaledNumber.From(1).Add(axisSize).Multiply(ScaledNumber.From(SurfaceEffectiveZero));
        exact = maximumSpeed.MagnitudeWithin(scale.Value.SpeedLimit) && scaledExtent.MagnitudeWithin(extentLimit);
        return true;
    }

    private PoleScale MeasurePoleScale(Bounds2d bounds)
    {
        var (u, v) = MeasureDerivativeLengths(bounds);
        var sizeU = u.Multiply(ScaledNumber.From(bounds.U.Length));
        var sizeV = v.Multiply(ScaledNumber.From(bounds.V.Length));
        var size = ScaledLength(sizeU, sizeV, default);
        var one = ScaledNumber.From(1);
        var speedLimit = (size.MagnitudeWithin(one) ? one : size).Multiply(ScaledNumber.From(SurfaceNeighborhoodTolerance));
        return new(sizeU, sizeV, speedLimit);
    }

    private static Point2d ParameterOnPoleSide(Bounds2d bounds, SurfaceBoundarySides side, double fraction) => side switch
    {
        SurfaceBoundarySides.MinimumU => new(bounds.Min.X, bounds.V.Evaluate(fraction)),
        SurfaceBoundarySides.MinimumV => new(bounds.U.Evaluate(fraction), bounds.Min.Y),
        SurfaceBoundarySides.MaximumU => new(bounds.Max.X, bounds.V.Evaluate(fraction)),
        _ => new(bounds.U.Evaluate(fraction), bounds.Max.Y),
    };

    private static bool IsConstantPoleU(SurfaceBoundarySides side) =>
        side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;

    private static bool CouldApproachPole(ScaledNumber length, ScaledNumber total, ScaledNumber other) =>
        IsShorter(length, ScaledNumber.From(1e-3)) &&
        (IsShorter(total, other.Multiply(ScaledNumber.From(SurfaceNeighborhoodTolerance))) ||
         IsShorter(total, ScaledNumber.From(SurfaceEffectiveZero * 100)));

    private static bool IsShrinkingTowardPole(
        SurfaceTaylorControl tangent, ScaledNumber length, ScaledNumber total, SurfaceTaylorControl mixed,
        double parameter, ParameterInterval range)
    {
        var change = tangent.Coordinates.Dot(mixed.Coordinates).Divide(length);
        var midpoint = Midpoint(range);
        return !change.MagnitudeWithin(total) &&
            (parameter < midpoint && change.Significand > 0 || parameter > midpoint && change.Significand < 0);
    }

    private static void ValidatePoleTolerance(double tolerance, string name)
    {
        if (!(double.IsFinite(tolerance) && tolerance >= 0))
            throw new ArgumentOutOfRangeException(name);
    }

    private readonly record struct PoleScale(ScaledNumber U, ScaledNumber V, ScaledNumber SpeedLimit);
}
