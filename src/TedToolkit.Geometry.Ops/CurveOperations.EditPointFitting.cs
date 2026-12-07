// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the edit-point and closed control-point entry points in SolidCore's solidcore-ops/src/curve_fit.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>A certified edit-point interpolation with endpoint directions selected from the requested planes.</summary>
/// <param name="Curve">The clamped interpolating spline.</param>
/// <param name="DeviationBound">The bound on the edit-point residuals in model units.</param>
/// <param name="StartDirection">The held unit tangent at the start, or null for a free endpoint.</param>
/// <param name="EndDirection">The held unit tangent at the end, or null for a free endpoint.</param>
public readonly record struct PlaneConstrainedSplineFit(SplineCurveRecord Curve, double DeviationBound,
    Vector3d? StartDirection, Vector3d? EndDirection);

public static partial class CurveOperations
{
    /// <summary>Interpolates edit points at chord-length parameters with optional endpoint tangent directions.</summary>
    /// <param name="points">The edit points in order with no identical consecutive points.</param>
    /// <param name="degree">A degree from one through 16, below the number of point and direction conditions.</param>
    /// <param name="startDirection">The optional tangent toward increasing parameter at the start.</param>
    /// <param name="endDirection">The optional tangent toward increasing parameter at the end.</param>
    /// <returns>The portable spline and the bound on its residuals at the edit points.</returns>
    /// <exception cref="ArgumentException">The points, degree, or a direction are invalid.</exception>
    public static (SplineCurveRecord Curve, double DeviationBound) InterpolateEditPoints(ReadOnlySpan<Coordinate3> points,
        int degree, Vector3d? startDirection = null, Vector3d? endDirection = null)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumEditableSplineDegree);
        return FitEditPoints(ReadFitSamples(points, 2), degree, startDirection, endDirection);
    }

    /// <summary>Interpolates edit points and holds each endpoint normal to its requested plane when the samples leave that plane.</summary>
    /// <param name="points">The edit points in order with no identical consecutive points.</param>
    /// <param name="degree">A degree from one through 16, below the number of point and imposed direction conditions.</param>
    /// <param name="startPlaneNormal">The optional normal of the plane through the start.</param>
    /// <param name="endPlaneNormal">The optional normal of the plane through the end.</param>
    /// <returns>The spline, bound, and unit directions actually imposed.</returns>
    /// <exception cref="ArgumentException">The points, degree, or a normal are invalid.</exception>
    public static PlaneConstrainedSplineFit InterpolateEditPointsSquareToPlanes(ReadOnlySpan<Coordinate3> points,
        int degree, Coordinate3? startPlaneNormal = null, Coordinate3? endPlaneNormal = null)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumEditableSplineDegree);
        var samples = ReadFitSamples(points, 2);
        var start = startPlaneNormal is { } s
            ? BSplineCurve.GetEditPointDirectionNormalToPlane(samples, ReadFitNormal(s, nameof(startPlaneNormal)), CurveEnd.Start) : null;
        var end = endPlaneNormal is { } e
            ? BSplineCurve.GetEditPointDirectionNormalToPlane(samples, ReadFitNormal(e, nameof(endPlaneNormal)), CurveEnd.End) : null;
        var (curve, bound) = FitEditPoints(samples, degree, start, end);
        return new(curve, bound, start, end);
    }

    /// <summary>Creates a portable uniform periodic spline from a closed control polygon.</summary>
    /// <param name="points">At least three points in traversal order, without appending the first point again to close the polygon.</param>
    /// <param name="degree">A degree from one through 16 and below the number of points.</param>
    /// <returns>The spline with wrapped controls and unclamped knots.</returns>
    /// <exception cref="ArgumentException">The controls or degree are invalid.</exception>
    public static SplineCurveRecord CreateClosedControlPointSpline(ReadOnlySpan<Coordinate3> points, int degree)
    {
        ArgumentOutOfRangeException.ThrowIfGreaterThan(degree, MaximumEditableSplineDegree);
        var curve = BSplineCurve.CreatePeriodicFromControlPoints(ReadFitSamples(points, 3), degree);
        return (SplineCurveRecord)CurveConverter.ToRecord(curve);
    }

    private static (SplineCurveRecord Curve, double DeviationBound) FitEditPoints(Point3d[] points, int degree,
        Vector3d? start, Vector3d? end)
    {
        var (curve, bound) = BSplineCurve.InterpolateEditPoints(points, degree, start, end);
        return ((SplineCurveRecord)CurveConverter.ToRecord(curve), bound);
    }

    private static Point3d[] ReadFitSamples(ReadOnlySpan<Coordinate3> points, int minimumCount)
    {
        if (points.Length < minimumCount || points.Length > MaximumFitControlPoints)
            throw new ArgumentOutOfRangeException(nameof(points));
        var samples = new Point3d[points.Length];
        for (var i = 0; i < samples.Length; i++)
            samples[i] = ReadFitPoint(points[i], nameof(points));
        return samples;
    }

    private static Vector3d ReadFitNormal(Coordinate3 coordinate, string argument)
    {
        var point = ReadFitPoint(coordinate, argument);
        return new(point.X, point.Y, point.Z);
    }
}
