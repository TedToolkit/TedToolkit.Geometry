// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurfOfRevolution::GlobalPointSolveSTEP, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class SurfaceOfRevolution3d
{
    private const double PointQueryRoundoff = 8 * 2.220446049250313e-16;

    /// <summary>Finds bounded distance extrema, normal points, or contacts in the STEP coordinates.</summary>
    /// <param name="target">The finite model-space target.</param>
    /// <param name="options">The operation and its model-space tolerance and distance limit.</param>
    /// <param name="domain">A closed rectangle inside <see cref="StepDomain"/>, or null for the whole STEP domain.</param>
    /// <returns>The STEP parameter pairs and rectangular solution families, ordered by their lower UV coordinates.</returns>
    /// <remarks>The search can retain both sides of a closed seam. An axial target is resolved on a meridian and
    /// returns continuous angular families. Spherical queries use angular extrema and meridian arcs.
    /// A planar profile that crosses the axis can also supply a solution on the opposite meridian.
    /// The general search uses the exact rational surface representation.</remarks>
    /// <exception cref="ArgumentException">The target is nonfinite or the generating curve cannot form a rational surface.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A search option or domain is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved in double precision.</exception>
    public SurfacePointSolution[] SolveStepPoint(Point3d target, SurfacePointSearchOptions options = default, Bounds2d? domain = null)
    {
        BSplineSurface.ValidatePointSearch(target, options);
        var bounds = domain ?? StepDomain;
        if (!(bounds.Width >= 0 && bounds.Height >= 0 && double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height) &&
            StepDomain.U.Contains(bounds.Min.X) && StepDomain.U.Contains(bounds.Max.X) &&
            StepDomain.V.Contains(bounds.Min.Y) && StepDomain.V.Contains(bounds.Max.Y)))
            throw new ArgumentOutOfRangeException(nameof(domain));
        var local = Frame.ToLocal(target);
        var roundoff = PointQueryRoundoff * Math.Max(target.MaximumMagnitude, Frame.Origin.MaximumMagnitude);
        var radialDistance = double.Hypot(local.X, local.Y);
        var axis = local.IsFinite && radialDistance <= roundoff;
        if (!axis && _circularProfile && _firstRadius == 0 && local.IsFinite && double.IsFinite(radialDistance))
            return SolveSphericalPoint(target, local, bounds, options);
        if (!axis && local.IsFinite && double.IsFinite(radialDistance) &&
            TrySolveFarSideDrop(target, local, radialDistance, bounds, options, out var drops))
            return drops;

        var splineBounds = new Bounds2d(ConvertStepToSpline(bounds.Min.X, bounds.Min.Y), ConvertStepToSpline(bounds.Max.X, bounds.Max.Y));
        var spline = ToBSplineSurface();
        var solutions = axis ? SolveOnAxis(spline, splineBounds, bounds, target, local.Z, options) :
            spline.SolvePoint(target, options, splineBounds).Select(solution => ReadStepSolution(solution.Parameters, bounds, target));
        return OrderStepSolutions(solutions).ToArray();
    }

    private IEnumerable<SurfacePointSolution> SolveOnAxis(BSplineSurface spline, Bounds2d splineBounds, Bounds2d bounds,
        Point3d target, double height, SurfacePointSearchOptions options)
    {
        // Rotation leaves distance and V stationarity invariant on the axis.
        // Searching one meridian avoids resolving a zero angular gradient by subdivision.
        if (splineBounds.Height == 0)
        {
            var solution = EvaluateSolution(bounds, target);
            if (MeetsDistanceLimit(solution.Distance, options))
                yield return solution;
            yield break;
        }

        var meridian = spline.CreateIsoCurveAtU(splineBounds.Min.X, splineBounds.V);
        var projected = Frame.ToWorld(new Point3d(0, 0, height));
        var curveOptions = MeridianSearchOptions(options);
        foreach (var meridianSolution in meridian.SolvePoint(projected, curveOptions))
        {
            if (options.Query == SurfacePointQuery.Normal && !MeetsDistanceLimit(meridianSolution.Distance, options))
                continue;
            var min = bounds.V.Clamp(ConvertSplineToStep(new(splineBounds.Min.X, meridianSolution.Parameters.Min)).Y);
            var max = bounds.V.Clamp(ConvertSplineToStep(new(splineBounds.Min.X, meridianSolution.Parameters.Max)).Y);
            yield return EvaluateSolution(new(bounds.U, new ParameterInterval(min, max)), target);
        }
    }

    private static CurvePointSearchOptions MeridianSearchOptions(SurfacePointSearchOptions options)
    {
        var query = options.Query switch
        {
            SurfacePointQuery.Closest => CurvePointQuery.Closest,
            SurfacePointQuery.Farthest => CurvePointQuery.Farthest,
            SurfacePointQuery.Normal => CurvePointQuery.Normal,
            _ => CurvePointQuery.Intersect,
        };
        return new(query, options.DistanceTolerance, options.SingleResult,
            query is CurvePointQuery.Closest or CurvePointQuery.Farthest ? options.DistanceLimit : null);
    }

    private static IOrderedEnumerable<SurfacePointSolution> OrderStepSolutions(IEnumerable<SurfacePointSolution> solutions) =>
        solutions.OrderBy(solution => solution.Parameters.Min.X).ThenBy(solution => solution.Parameters.Min.Y)
            .ThenBy(solution => solution.Parameters.Max.X).ThenBy(solution => solution.Parameters.Max.Y);

    private SurfacePointSolution ReadStepSolution(Bounds2d splineParameters, Bounds2d bounds, Point3d target) =>
        EvaluateSolution(new(bounds.Clamp(ConvertSplineToStep(splineParameters.Min)), bounds.Clamp(ConvertSplineToStep(splineParameters.Max))), target);

    private SurfacePointSolution EvaluateSolution(Bounds2d parameters, Point3d target)
    {
        var point = EvaluateStep(parameters.Min.X, parameters.Min.Y);
        var distance = point.OffsetFrom(target).Length;
        if (!double.IsFinite(distance))
            throw new ArithmeticException("The STEP surface point witness distance exceeds double precision.");
        return new(parameters, point, distance);
    }

    private static bool MeetsDistanceLimit(double distance, SurfacePointSearchOptions options) => options.Query switch
    {
        SurfacePointQuery.Intersect => distance <= options.DistanceTolerance,
        SurfacePointQuery.Farthest when options.DistanceLimit is { } minimum => distance >= minimum - options.DistanceTolerance,
        _ => options.DistanceLimit is not { } maximum || distance <= maximum + options.DistanceTolerance,
    };
}
