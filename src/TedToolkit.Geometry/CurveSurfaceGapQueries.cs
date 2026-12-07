// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCurve::SurfaceMaxDistanceBetween in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A measured directed gap from a curve to a bounded surface.</summary>
/// <param name="ClosestTarget">The nearest surface point found at the reported curve sample.</param>
/// <param name="SampleParameter">The source curve parameter of the sample.</param>
/// <param name="SampleSide">The source curve's evaluation side.</param>
/// <param name="SamplePoint">The evaluated position on the source curve.</param>
/// <param name="ExceededLimit">Whether the search stopped at a distance above the requested limit.</param>
/// <param name="SamplesEvaluated">The number of measured gaps, including refinement samples.</param>
public readonly record struct CurveSurfaceGapResult(SurfacePointDrop ClosestTarget, double SampleParameter,
    SplineKnotSide SampleSide, Point3d SamplePoint, bool ExceededLimit, int SamplesEvaluated)
{
    /// <summary>Gets the spatial distance between the reported positions.</summary>
    public double Distance => ClosestTarget.Distance;
}

public static partial class CurveGapQueries
{
    /// <summary>Estimates the maximum of the distances from the sampled curve to the bounded surface.</summary>
    /// <param name="sampled">The curve to sample.</param>
    /// <param name="target">The spline surface used for closest-point drops.</param>
    /// <param name="sampledInterval">The closed source interval, or null for the natural curve domain.</param>
    /// <param name="targetDomain">The closed target UV rectangle, or null for the active surface domain.</param>
    /// <param name="options">The sample count, traversal direction, and optional early stopping distance.</param>
    /// <returns>The largest measured gap or the first measured gap strictly above the stopping distance.</returns>
    /// <remarks>
    /// Each measurement searches the entire bounded target, including its interior, edges, and corners.
    /// Default sampling includes source knots and their one-sided positions and refines local peaks.
    /// An explicit sample count uses uniformly spaced parameters. A point interval is evaluated once.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The curve or surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, sample count, or stopping distance is invalid.</exception>
    /// <exception cref="ArithmeticException">A source sample or surface drop cannot be resolved within double precision.</exception>
    public static CurveSurfaceGapResult EstimateMaximumSurfaceGapTo(this ICurve3d sampled, BSplineSurface target,
        ParameterInterval? sampledInterval = null, Bounds2d? targetDomain = null, CurveGapSearchOptions options = default)
    {
        ArgumentNullException.ThrowIfNull(sampled);
        ArgumentNullException.ThrowIfNull(target);
        ValidateOptions(options);
        var sampleDomain = ValidateInterval(sampled, sampledInterval, nameof(sampledInterval));
        var domain = target.ValidateActiveDomain(targetDomain, nameof(targetDomain));
        Point2d? preferred = null;
        var search = new GapSearch<SurfacePointDrop>(sampled, sampleDomain, options, Measure);
        var (best, exceeded, count) = search.Run(endpointsOnly: false, () => target.CountInteriorKnotLines(domain));
        return new(best.Witness, best.Parameter, best.Side, best.Point, exceeded, count);

        (SurfacePointDrop Witness, double Distance) Measure(Point3d point, double _, bool ordered)
        {
            if (!target.TryDropPoint(point, out var drop, domain, preferredParameters: ordered ? preferred : null))
                throw new ArithmeticException("The bounded surface drop returned no closest point.");
            if (ordered)
                preferred = drop.Parameters;
            return (drop, drop.Distance);
        }
    }
}
