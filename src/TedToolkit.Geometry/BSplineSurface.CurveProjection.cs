// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts project_curve_onto_surface in SolidCore's topology/api_projection.rs.

namespace TedToolkit.Geometry;

/// <summary>A bounded normal projection and its optional standalone spatial spline.</summary>
/// <param name="Trace">The UV spline and its composition with the target surface.</param>
/// <param name="SpatialSpline">The fitted model-space spline, or null when no fit was requested.</param>
public readonly record struct SurfaceCurveProjection(CurveOnSurface Trace, BSplineCurve? SpatialSpline);

public sealed partial class BSplineSurface
{
    /// <summary>Projects a spline normally onto this surface and trims the traces to its active domain.</summary>
    /// <param name="curve">The bounded source spline.</param>
    /// <param name="liftTolerance">The positive finite tolerance for an optional standalone spatial spline. Null returns only the surface trace.</param>
    /// <returns>Paired traces in source parameter order. A projection with no retained trace returns an empty array.</returns>
    /// <remarks>The tracing tolerance is the source bounding-box diagonal, with a minimum of one model unit.
    /// The search starts with the equivalent closest branches and retains distant pieces on the traced branches.</remarks>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The lift tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A projection or requested lift could not be computed within the available precision.</exception>
    public SurfaceCurveProjection[] ProjectCurve(BSplineCurve curve, double? liftTolerance = null)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (liftTolerance is { } tolerance && !(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(liftTolerance));

        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        var dropTolerance = Math.Max(1, curve.GetEdgeControlBounds(interval).Size.Length);
        if (!double.IsFinite(dropTolerance))
            throw new ArithmeticException("The source spline's box diagonal exceeds the finite range.");

        var traces = ReadProjectionTraces(curve, interval, dropTolerance);
        return Array.ConvertAll(traces, trace => new SurfaceCurveProjection(trace, liftTolerance is { } fitTolerance
            ? LiftCurve(trace.ParameterCurve, fitTolerance, surfaceDomain: trace.SurfaceDomain).Curve : null));
    }

    private CurveOnSurface[] ReadProjectionTraces(BSplineCurve curve, ParameterInterval interval, double dropTolerance)
    {
        var bounds = ValidateActiveDomain(null, nameof(curve));
        if (SurfaceParameterCurves.TryReadAffinePatch(this, relativeTolerance: 0) is { } plane)
        {
            var projected = plane.DropCurve(curve, bounds, 1e-12, interval);
            if (projected is [{ } exact] && exact.Trace.DomainStart == interval.Min && exact.Trace.DomainEnd == interval.Max)
                return [new(this, exact.Trace.ParameterCurve, bounds)];
            if (TryFitAffineBoundaryProjection(plane, bounds, curve, interval, dropTolerance) is { } boundary)
                return [new(this, boundary, bounds)];
        }

        var whole = DropCurve(curve, SurfaceCurveDropBranchSelection.AllClosest, dropTolerance, interval, bounds);
        var drops = whole.Length != 0 ? whole :
            DropAndTrimCurve(curve, SurfaceCurveDropBranchSelection.AllClosest, dropTolerance, interval, bounds);
        return Array.ConvertAll(drops, drop => drop.Trace);
    }

    private static BSplineCurve? TryFitAffineBoundaryProjection(PlanarSurface3d plane, Bounds2d bounds,
        BSplineCurve curve, ParameterInterval interval, double tolerance)
    {
        if (curve.Degree != 1 || curve.ControlPoints.Length != 2 ||
            !curve.Weights.IsEmpty && curve.Weights[0] != curve.Weights[1] ||
            !plane.AxisU.TryNormalizeDirection(out var unitU) || !plane.AxisV.TryNormalizeDirection(out var unitV) ||
            Math.Abs(unitU.Dot(unitV)) > 1e-12)
            return null;

        var first = plane.GetParameters(curve.Evaluate(interval.Min));
        var last = plane.GetParameters(curve.Evaluate(interval.Max));
        var start = Clamp(first);
        var end = Clamp(last);
        if (start == end)
            return null;

        var rate = last.OffsetFrom(first);
        if (!double.IsFinite(rate.X) || !double.IsFinite(rate.Y))
            return null;

        // SolidCore's FixBoundaryTangents removes the across-boundary component when both endpoints run along one side.
        var stepU = Math.Abs(end.X - start.X);
        var stepV = Math.Abs(end.Y - start.Y);
        var du = Math.Abs(rate.X);
        var dv = Math.Abs(rate.Y);
        var tangent = new Vector3d(
            stepU < stepV && RunsAlong(start.X, end.X, bounds.U, tolerance / (plane.AxisU.Length + 1), du <= dv) ? 0 : rate.X,
            stepV < stepU && RunsAlong(start.Y, end.Y, bounds.V, tolerance / (plane.AxisV.Length + 1), dv <= du) ? 0 : rate.Y, 0);
        var span = new HermiteCurve3d(new(start.X, start.Y, 0), tangent, new(end.X, end.Y, 0), tangent);
        Span<Point3d> controls = stackalloc Point3d[4];
        span.CopyBezierControlPoints(controls);
        foreach (var control in controls)
            if (!bounds.Contains(new(control.X, control.Y)))
                return null;

        // SolidCore's whole-span accuracy check samples the three interior quarter stations.
        for (var i = 1; i <= 3; i++)
        {
            var fraction = i / 4d;
            var uv = span.Evaluate(fraction);
            var differenceU = uv.X - double.Lerp(first.X, last.X, fraction);
            var differenceV = uv.Y - double.Lerp(first.Y, last.Y, fraction);
            if (!(plane.AxisU.Scale(differenceU).Add(plane.AxisV.Scale(differenceV)).Length <= tolerance))
                return null;
        }

        return new BSplineCurve(3, controls,
            [interval.Min, interval.Min, interval.Min, interval.Min, interval.Max, interval.Max, interval.Max, interval.Max]);

        Point2d Clamp(Point2d value) => new(Math.Clamp(value.X, bounds.Min.X, bounds.Max.X),
            Math.Clamp(value.Y, bounds.Min.Y, bounds.Max.Y));

        static bool RunsAlong(double first, double last, ParameterInterval bounds, double tolerance, bool mostlyAlong)
        {
            return OnSide(first, bounds.Min) && OnSide(last, bounds.Min) || OnSide(first, bounds.Max) && OnSide(last, bounds.Max);

            bool OnSide(double value, double side) => value == side || mostlyAlong && Math.Abs(value - side) < tolerance;
        }
    }
}
