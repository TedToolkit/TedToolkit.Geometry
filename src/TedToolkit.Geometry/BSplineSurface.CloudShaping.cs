// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_SrfShapeApproxPts and its position-constraint solve in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The highest cross-boundary derivative order preserved on each edge.</summary>
/// <param name="MinimumU">The order at minimum U. Zero preserves position.</param>
/// <param name="MaximumU">The order at maximum U. Zero preserves position.</param>
/// <param name="MinimumV">The order at minimum V. Zero preserves position.</param>
/// <param name="MaximumV">The order at maximum V. Zero preserves position.</param>
public readonly record struct SurfaceShapingBoundaryOrders(int MinimumU, int MaximumU, int MinimumV, int MaximumV);

/// <summary>The outcome of shaping a surface toward an ordered point cloud.</summary>
/// <param name="Surface">The surface from the stopping pass, or the original surface if no fit was performed.</param>
/// <param name="WithinTolerance">Whether the maximum filtered error is strictly below the requested tolerance.</param>
/// <param name="MaximumFilteredError">The largest windowed mean residual, or positive infinity when no sites were retained.</param>
/// <param name="ProjectedPointCount">The number of retained interior projection sites, including duplicates.</param>
/// <param name="FittingPasses">The number of control-point solves performed.</param>
public readonly record struct SurfaceCloudShapingResult(
    BSplineSurface Surface, bool WithinTolerance, double MaximumFilteredError, int ProjectedPointCount, int FittingPasses);

public sealed partial class BSplineSurface
{
    /// <summary>Deforms the interior of the surface toward spatial samples by solving for control-point displacements.</summary>
    /// <param name="points">Finite points in scan order. The residual filter uses consecutive retained points.</param>
    /// <param name="tolerance">The finite positive target for the maximum filtered error, in model units.</param>
    /// <param name="boundaryOrders">The inclusive cross-boundary derivative orders, from zero through the degree in each axis.</param>
    /// <returns>The stopping surface and its fit statistics.</returns>
    /// <remarks>
    /// Samples are projected once onto this surface. Drops at or near the boundary are discarded.
    /// The fit may insert knots and clamp the active domain while retaining its parameterization.
    /// Each pass fits against the same projections and stops when the tolerance is met, the error
    /// increases or stalls, or further refinement is unavailable.
    /// </remarks>
    /// <exception cref="ArgumentException">A sample is nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or a boundary order is invalid.</exception>
    /// <exception cref="ArithmeticException">A projection, displacement, or fit cannot be represented in finite precision.</exception>
    public SurfaceCloudShapingResult ShapeToPointCloud(ReadOnlySpan<Point3d> points, double tolerance,
        SurfaceShapingBoundaryOrders boundaryOrders = default)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if ((uint)boundaryOrders.MinimumU > (uint)DegreeU || (uint)boundaryOrders.MaximumU > (uint)DegreeU ||
            (uint)boundaryOrders.MinimumV > (uint)DegreeV || (uint)boundaryOrders.MaximumV > (uint)DegreeV)
            throw new ArgumentOutOfRangeException(nameof(boundaryOrders));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("Cloud points must be finite.", nameof(points));
        if (points.IsEmpty)
            return new(this, false, double.PositiveInfinity, 0, 0);

        var bounds = ValidateActiveDomain(null, nameof(points));
        var sites = ProjectCloud(points, bounds);
        if (sites.Count == 0)
            return new(this, false, double.PositiveInfinity, 0, 0);

        var radius = Math.Max(1, (sites.Count - 1) / 20);
        var distances = new double[sites.Count];
        var (error, _) = MeasureCloudError(sites, radius, distances);
        if (error < tolerance)
            return new(this, true, error, sites.Count, 0);

        var basis = Extract(bounds);
        var incrementU = Math.Max(1, (basis.ControlPointCountU - 1) / 2);
        var incrementV = Math.Max(1, (basis.ControlPointCountV - 1) / 2);
        var fitted = this;
        var passes = 0;
        while (true)
        {
            if (basis.FitCloudDisplacements(sites, boundaryOrders) is { } candidate)
            {
                var (maximum, mean) = candidate.MeasureCloudError(sites, radius, distances);
                var within = maximum < tolerance;
                var stalled = passes > 0 && (maximum > error || Math.Abs(maximum - error) < .01 * mean);
                error = maximum;
                fitted = candidate;
                passes++;
                if (within || stalled)
                    return new(fitted, within, error, sites.Count, passes);
            }

            var countU = GetCloudInsertionCount(basis.ControlPointCountU, sites.Count, incrementU);
            var countV = GetCloudInsertionCount(basis.ControlPointCountV, sites.Count, incrementV);
            var knotsU = CloudInsertions(basis.KnotsU, basis.DegreeU, countU);
            var knotsV = CloudInsertions(basis.KnotsV, basis.DegreeV, countV);
            if ((knotsU.Length == 0 && knotsV.Length == 0) ||
                (basis.ControlPointCountU + (long)knotsU.Length) * (basis.ControlPointCountV + (long)knotsV.Length) > Array.MaxLength)
                return new(fitted, false, error, sites.Count, passes);
            basis = basis.InsertKnotsU(knotsU).InsertKnotsV(knotsV);
        }
    }

    private List<CloudShapingSite> ProjectCloud(ReadOnlySpan<Point3d> points, Bounds2d bounds)
    {
        var widthU = bounds.U.Length;
        var widthV = bounds.V.Length;
        var marginU = .005 / MeasureControlPolygons(alongU: true).Mean.ToDouble();
        var marginV = .005 / MeasureControlPolygons(alongU: false).Mean.ToDouble();
        var sites = new List<CloudShapingSite>(points.Length);
        if (!(marginU < .5 && marginV < .5))
            return sites;

        foreach (var point in points)
        {
            if (!TryDropPoint(point, out var drop, bounds))
                continue;
            var uv = drop.Parameters;
            if (!((uv.X - bounds.Min.X) / widthU > marginU && (bounds.Max.X - uv.X) / widthU > marginU &&
                  (uv.Y - bounds.Min.Y) / widthV > marginV && (bounds.Max.Y - uv.Y) / widthV > marginV))
                continue;
            var origin = EvaluateCore(uv.X, uv.Y, false, SplineKnotSide.Left, SplineKnotSide.Left).Point;
            sites.Add(new(uv, point, point.OffsetFrom(origin)));
        }
        return sites;
    }

    private (double Maximum, double Mean) MeasureCloudError(List<CloudShapingSite> sites, int radius, Span<double> distances)
    {
        var scale = 0d;
        for (var i = 0; i < sites.Count; i++)
        {
            var (uv, target, _) = sites[i];
            var point = EvaluateCore(uv.X, uv.Y, false, SplineKnotSide.Left, SplineKnotSide.Left).Point;
            distances[i] = target.OffsetFrom(point).Length;
            scale = Math.Max(scale, distances[i]);
        }
        if (!double.IsFinite(scale))
            throw new ArithmeticException("A cloud residual exceeds the finite double range.");
        if (scale == 0)
            return (0, 0);

        var maximum = 0d;
        var total = 0d;
        var sum = 0d;
        var first = 0;
        var last = 0;
        for (var i = 0; i < distances.Length; i++)
        {
            var end = Math.Min(distances.Length, i + radius + 1L);
            while (last < end)
                sum += distances[last++] / scale;
            while (first < i - radius)
                sum -= distances[first++] / scale;
            var error = Math.Clamp(sum / (last - first), 0, 1);
            maximum = Math.Max(maximum, error);
            total += error;
        }
        return (scale * maximum, scale * (total / distances.Length));
    }

    private BSplineSurface? FitCloudDisplacements(List<CloudShapingSite> sites, SurfaceShapingBoundaryOrders orders)
    {
        var constraints = new SurfaceDerivativeConstraint[sites.Count];
        var displacements = new Vector3d[sites.Count];
        for (var row = 0; row < sites.Count; row++)
        {
            constraints[row] = new(sites[row].Parameters, SideU: SplineKnotSide.Left, SideV: SplineKnotSide.Left);
            displacements[row] = sites[row].Displacement;
        }
        var moveU = CloudMovableControls(ControlPointCountU, orders.MinimumU, orders.MaximumU);
        var moveV = CloudMovableControls(ControlPointCountV, orders.MinimumV, orders.MaximumV);
        var solver = PrepareDerivativeShaping(constraints, moveU, moveV);
        return solver.MovableControlPointCount == 0 ? null : solver.Apply(this, displacements);
    }

    private static bool[] CloudMovableControls(int count, int minimum, int maximum)
    {
        var flags = new bool[count];
        var length = count - minimum - maximum - 2;
        if (length > 0)
            flags.AsSpan(minimum + 1, length).Fill(true);
        return flags;
    }

    private static int GetCloudInsertionCount(int controlCount, int siteCount, int increment) =>
        controlCount >= siteCount ? 0 : Math.Min(increment, (siteCount - controlCount) / 2) + 1;

    private static double[] CloudInsertions(ReadOnlySpan<double> knots, int degree, int count)
    {
        if (count == 0)
            return [];
        var active = new List<double>(knots[degree..^degree].ToArray());
        var inserted = new List<double>(count);
        for (var k = 0; k < count; k++)
        {
            var widest = 0d;
            var selected = -1;
            var midpoint = 0d;
            for (var i = 1; i < active.Count; i++)
            {
                var a = active[i - 1];
                var b = active[i];
                var width = b - a;
                if (!(width > widest))
                    continue;
                var middle = a + b;
                middle = double.IsFinite(middle) ? middle * .5 : a * .5 + b * .5;
                if (!(a < middle && middle < b))
                    continue;
                widest = width;
                selected = i;
                midpoint = middle;
            }
            if (selected < 0)
                break;
            active.Insert(selected, midpoint);
            inserted.Add(midpoint);
        }
        inserted.Sort();
        return inserted.ToArray();
    }

    private readonly record struct CloudShapingSite(Point2d Parameters, Point3d Target, Vector3d Displacement);
}
