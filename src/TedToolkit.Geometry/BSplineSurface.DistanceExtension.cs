// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_SrfExtendByDist and SmBSplineSurface::CreateExtendedSurface, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Extends one specified edge by approximately the given model distance.</summary>
    /// <param name="distance">A finite, nonnegative distance in model units.</param>
    /// <param name="side">Exactly one boundary of the active rectangle.</param>
    /// <param name="mode">The construction at the extended edge.</param>
    /// <param name="relativeTolerance">The finite positive relative length tolerance, at most one, for the sampled curves.</param>
    /// <returns>The extended surface, or this instance for zero distance.</returns>
    /// <remarks>
    /// Five cross-sections supply candidate extension parameters. Their successful shifts are averaged
    /// to give the common surface bound. The length of an individual section of the resulting surface can vary.
    /// This operation attempts the specified edge directly, including on a closed axis.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">An argument is invalid.</exception>
    /// <exception cref="ArithmeticException">An exterior bound or a valid extended net cannot be formed.</exception>
    public BSplineSurface ExtendBoundaryByDistance(double distance, SurfaceBoundarySides side,
        SurfaceExtensionMode mode = SurfaceExtensionMode.MaximumContinuity, double relativeTolerance = 1e-8)
    {
        ValidateSurfaceExtensionDistance(distance, mode, relativeTolerance);
        if (side is not (SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU or
            SurfaceBoundarySides.MinimumV or SurfaceBoundarySides.MaximumV))
            throw new ArgumentOutOfRangeException(nameof(side));
        return distance == 0 ? this : ExtendSurfaceDistanceCore(distance, side, mode, relativeTolerance, 0);
    }

    /// <summary>Extends the selected open boundaries by approximately the given model distance.</summary>
    /// <param name="distance">A finite, nonnegative distance in model units, requested separately for each eligible side.</param>
    /// <param name="sides">The boundaries to consider.</param>
    /// <param name="mode">The construction at the extended edges.</param>
    /// <param name="relativeTolerance">The finite positive relative length tolerance, at most one, for the sampled curves.</param>
    /// <returns>The extended surface, or this instance when no extension is needed.</returns>
    /// <remarks>
    /// Closed axes and sides excluded by the original corner singularities are skipped. The order is
    /// minimum U, maximum U, minimum V, then maximum V. A failed initial extension retries with
    /// shorter distances and adds larger stages after a successful retry.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">An argument is invalid.</exception>
    /// <exception cref="ArithmeticException">A selected edge cannot be extended within the supported numerical range.</exception>
    public BSplineSurface ExtendByDistance(double distance, SurfaceBoundarySides sides = SurfaceBoundarySides.All,
        SurfaceExtensionMode mode = SurfaceExtensionMode.MaximumContinuity, double relativeTolerance = 1e-8)
    {
        ValidateSurfaceExtensionDistance(distance, mode, relativeTolerance);
        if ((sides & ~SurfaceBoundarySides.All) != 0)
            throw new ArgumentOutOfRangeException(nameof(sides));
        if (sides == SurfaceBoundarySides.None || distance == 0)
            return this;

        const SurfaceBoundarySides uSides = SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MaximumU;
        const SurfaceBoundarySides vSides = SurfaceBoundarySides.MinimumV | SurfaceBoundarySides.MaximumV;
        if ((sides & uSides) != 0 && IsClosed(SurfaceParameterAxis.U))
            sides &= ~uSides;
        if ((sides & vSides) != 0 && IsClosed(SurfaceParameterAxis.V))
            sides &= ~vSides;
        if (sides == SurfaceBoundarySides.None)
            return this;

        sides &= ~ExcludeSingularExtensionBoundary(atStart: true);
        sides &= ~ExcludeSingularExtensionBoundary(atStart: false);
        var surface = this;
        ReadOnlySpan<SurfaceBoundarySides> order =
        [
            SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MaximumU,
            SurfaceBoundarySides.MinimumV, SurfaceBoundarySides.MaximumV,
        ];
        foreach (var side in order)
            if ((sides & side) != 0)
                surface = surface.ExtendSurfaceWithDistanceRetries(distance, side, mode, relativeTolerance);
        return surface;
    }

    private SurfaceBoundarySides ExcludeSingularExtensionBoundary(bool atStart)
    {
        var singularity = ClassifySingularity(atStart ? DomainU.Start : DomainU.End, atStart ? DomainV.Start : DomainV.End);
        return singularity switch
        {
            SurfaceSingularDirections.None => SurfaceBoundarySides.None,
            SurfaceSingularDirections.U => atStart ? SurfaceBoundarySides.MinimumV : SurfaceBoundarySides.MaximumV,
            _ => atStart ? SurfaceBoundarySides.MinimumU : SurfaceBoundarySides.MaximumU,
        };
    }

    private BSplineSurface ExtendSurfaceWithDistanceRetries(double distance, SurfaceBoundarySides side,
        SurfaceExtensionMode mode, double tolerance)
    {
        var step = distance;
        BSplineSurface extended;
        while (true)
        {
            try
            {
                extended = ExtendSurfaceDistanceCore(step, side, mode, tolerance, 0);
                break;
            }
            catch (ArithmeticException) when (step / 2 > 0 && step / 2 >= distance / 100)
            {
                step /= 2;
            }
        }

        while (step < distance / 2)
        {
            step *= 2;
            extended = extended.ExtendSurfaceDistanceCore(step, side, mode, tolerance, 0);
        }
        return extended;
    }

    private BSplineSurface ExtendSurfaceDistanceCore(double distance, SurfaceBoundarySides side,
        SurfaceExtensionMode mode, double tolerance, int depth)
    {
        if (depth > 10)
            throw new ArithmeticException("The distance extension exceeds the supported reflection depth.");
        var alongU = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MaximumU;
        var atStart = side is SurfaceBoundarySides.MinimumU or SurfaceBoundarySides.MinimumV;
        var axis = alongU ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var end = atStart ? CurveEnd.Start : CurveEnd.End;
        var domain = alongU ? DomainU : DomainV;
        var boundary = atStart ? domain.Start : domain.End;
        var transverse = alongU ? DomainV : DomainU;
        var sampling = new ParameterInterval(transverse.Start, transverse.End);
        var curveMode = mode switch
        {
            SurfaceExtensionMode.MaximumContinuity => CurveExtensionMode.MaximumContinuity,
            SurfaceExtensionMode.Ruled => CurveExtensionMode.Tangent,
            _ => CurveExtensionMode.Reflection,
        };
        ReadOnlySpan<double> samples = [.07, .19, .45, .73, .92];
        var sum = default(ScaledNumber);
        var count = 0;
        ArithmeticException? lastFailure = null;
        foreach (var fraction in samples)
        {
            var parameter = sampling.Evaluate(fraction);
            var curve = alongU ? CreateIsoCurveAtV(parameter) : CreateIsoCurveAtU(parameter);
            try
            {
                var extended = curve.ExtendByDistance(distance, end, curveMode, tolerance);
                var limit = atStart ? extended.DomainStart : extended.DomainEnd;
                sum = sum.Add(ScaledNumber.From(limit).Subtract(ScaledNumber.From(boundary)));
                count++;
            }
            catch (ArithmeticException failure)
            {
                lastFailure = failure;
            }
        }
        if (count == 0)
            throw new ArithmeticException("None of the sampled cross-sections could be extended.", lastFailure);

        var increment = sum.Divide(ScaledNumber.From(count));
        var width = ScaledNumber.From(domain.End).Subtract(ScaledNumber.From(domain.Start));
        if ((mode is SurfaceExtensionMode.Tangent or SurfaceExtensionMode.Reflection) &&
            !increment.MagnitudeWithin(width.Multiply(ScaledNumber.From(.9313))))
        {
            var length = atStart ? default(ScaledNumber).Subtract(increment) : increment;
            var ratio = width.Divide(ScaledNumber.From(2).Multiply(length));
            var tail = ScaledNumber.From(distance).Multiply(ratio).ToDouble();
            var head = distance - tail;
            if (!(tail > 0 && head > 0 && head < distance))
                throw new ArithmeticException("The requested distance cannot be split into representable reflection stages.");
            var first = ExtendSurfaceDistanceCore(head, side, mode, tolerance, depth + 1);
            return first.ExtendSurfaceDistanceCore(tail, side, mode, tolerance, depth + 1);
        }

        var target = ScaledNumber.From(boundary).Add(increment).ToDouble();
        if (!double.IsFinite(target) || (atStart ? target >= boundary : target <= boundary))
            throw new ArithmeticException("The outer bound cannot be represented in the active parameter scale.");
        if (mode == SurfaceExtensionMode.Ruled)
        {
            var knots = alongU ? _knotsU : _knotsV;
            var degree = alongU ? DegreeU : DegreeV;
            (_, target) = SnapSurfaceExtension(knots, degree, boundary, target);
        }
        return ExtendToParameter(target, axis, mode);
    }

    private static void ValidateSurfaceExtensionDistance(double distance, SurfaceExtensionMode mode, double relativeTolerance)
    {
        if (!(distance >= 0 && double.IsFinite(distance)))
            throw new ArgumentOutOfRangeException(nameof(distance));
        ValidateSurfaceExtensionMode(mode);
        SplineArcLength.ValidateRelativeTolerance(relativeTolerance);
    }
}
