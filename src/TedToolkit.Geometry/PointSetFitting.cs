// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the point-set fitting routines in SmGeomUtility.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Classifies samples at the distance tolerance used for a fit.</summary>
public enum PointSetKind
{
    /// <summary>The fit has no valid result.</summary>
    Unknown,
    /// <summary>The set contains no samples.</summary>
    Empty,
    /// <summary>All samples are within tolerance of the centroid.</summary>
    PointSized,
    /// <summary>All samples are within tolerance of the fitted line.</summary>
    Linear,
    /// <summary>All samples are within tolerance of the fitted plane.</summary>
    Planar,
    /// <summary>The samples exceed the tolerance of the requested fit.</summary>
    Scattered,
}

/// <summary>Describes a fitted point, line, or plane and its residual distances.</summary>
/// <param name="Kind">The classification at the requested tolerance.</param>
/// <param name="Centroid">The average of the samples, or the origin for an empty set.</param>
/// <param name="MaximumCentroidDistance">The largest sample distance from the centroid.</param>
/// <param name="MaximumResidual">
/// The largest sample distance from the fitted model. Line and plane requests without a line or plane leave it at zero.
/// </param>
/// <param name="Line">The fitted line for a line request or the linear fallback of a plane request.</param>
/// <param name="PlaneNormal">The unit normal of a fitted plane through the centroid, when present.</param>
public readonly record struct PointSetFit3d(
    PointSetKind Kind, Point3d Centroid, double MaximumCentroidDistance, double MaximumResidual,
    Line3d? Line = null, Vector3d? PlaneNormal = null);

/// <summary>The centroid and mean Euclidean distance to it for a planar point set.</summary>
/// <param name="Centroid">The arithmetic mean of the points.</param>
/// <param name="MeanDistance">The arithmetic mean of their distances to the centroid.</param>
public readonly record struct PointSetSummary2d(Point2d Centroid, double MeanDistance);

/// <summary>Fits points, lines, and planes to double-precision spatial samples.</summary>
public static partial class PointSetFitting
{
    /// <summary>Calculates the centroid and mean radial distance of a nonempty planar point set.</summary>
    /// <param name="points">The finite samples, in summation order.</param>
    /// <param name="summary">The centroid and mean distance on success, or the default value.</param>
    /// <returns>True when the set is nonempty and its coordinates and intermediate results are finite.</returns>
    public static bool TrySummarize(ReadOnlySpan<Point2d> points, out PointSetSummary2d summary)
    {
        // SolidCore's query/api_queries.rs::point_set_summary.
        summary = default;
        if (points.IsEmpty)
            return false;
        var x = 0d;
        var y = 0d;
        foreach (var point in points)
        {
            x += point.X;
            y += point.Y;
            if (!(double.IsFinite(x) && double.IsFinite(y)))
                return false;
        }
        var centroid = new Point2d(x / points.Length, y / points.Length);
        var sum = 0d;
        foreach (var point in points)
        {
            sum += point.DistanceTo(centroid);
            if (!double.IsFinite(sum))
                return false;
        }
        summary = new(centroid, sum / points.Length);
        return true;
    }

    /// <summary>Finds the centroid and the largest sample distance from it.</summary>
    /// <returns>False for invalid tolerance or sample coordinates, or when the result is non-finite.</returns>
    public static bool TryFitPoint(ReadOnlySpan<Point3d> points, double tolerance, out PointSetFit3d fit)
    {
        fit = default;
        if (tolerance < 0 || !double.IsFinite(tolerance) || !TryGetCentroid(points, out var centroid))
            return false;

        if (points.IsEmpty)
        {
            fit = new(PointSetKind.Empty, default, 0, 0);
            return true;
        }

        var maximum = 0.0;
        foreach (var point in points)
            maximum = Math.Max(maximum, point.OffsetFrom(centroid).Length);
        if (!double.IsFinite(maximum))
            return false;

        var kind = maximum <= tolerance ? PointSetKind.PointSized : PointSetKind.Scattered;
        fit = new(kind, centroid, maximum, maximum);
        return true;
    }

    /// <summary>Fits a least-squares line through the centroid and classifies the maximum orthogonal residual.</summary>
    /// <remarks>For empty and point-sized sets, the result has no line.</remarks>
    /// <returns>False for invalid data or when the fit cannot be computed.</returns>
    public static bool TryFitLine(ReadOnlySpan<Point3d> points, double tolerance, out PointSetFit3d fit) =>
        TryFitOrthogonal(points, tolerance, fitPlane: false, out fit);

    /// <summary>Fits a least-squares plane through the centroid, retaining a lower-dimension fit when it meets tolerance.</summary>
    /// <remarks>Planar and scattered results include a plane normal. Linear results include a line.</remarks>
    /// <returns>False for invalid data or when the fit cannot be computed.</returns>
    public static bool TryFitPlane(ReadOnlySpan<Point3d> points, double tolerance, out PointSetFit3d fit) =>
        TryFitOrthogonal(points, tolerance, fitPlane: true, out fit);

    internal static bool TryGetCentroid(ReadOnlySpan<Point3d> points, out Point3d centroid)
    {
        centroid = default;
        if (points.IsEmpty)
            return true;

        var origin = points[0];
        Vector3d sum = default;
        foreach (var point in points)
        {
            if (!point.IsFinite)
                return false;
            sum = sum.Add(point.OffsetFrom(origin));
        }

        var count = points.Length;
        var result = origin.Along(new(sum.X / count, sum.Y / count, sum.Z / count), 1);
        if (!result.IsFinite)
        {
            // Average incrementally when the differences from the first sample overflow.
            result = origin;
            for (var i = 1; i < points.Length; i++)
            {
                var point = points[i];
                var weight = i + 1.0;
                var difference = point.OffsetFrom(result);
                var adjustment = difference.IsFinite
                    ? new Vector3d(difference.X / weight, difference.Y / weight, difference.Z / weight)
                    : new Vector3d(point.X / weight - result.X / weight, point.Y / weight - result.Y / weight,
                        point.Z / weight - result.Z / weight);
                result = result.Along(adjustment, 1);
            }
            if (!result.IsFinite)
                return false;
        }

        centroid = result;
        return true;
    }

    private static bool TryFitOrthogonal(ReadOnlySpan<Point3d> points, double tolerance, bool fitPlane, out PointSetFit3d fit)
    {
        fit = default;
        if (!TryFitPoint(points, tolerance, out var pointFit))
            return false;
        if (pointFit.Kind != PointSetKind.Scattered)
        {
            fit = pointFit with { MaximumResidual = 0 };
            return true;
        }

        var centroid = pointFit.Centroid;
        var radius = pointFit.MaximumCentroidDistance;
        var scatter = BuildScatterMatrix(points, centroid, radius);
        Span<double> values = stackalloc double[3];
        Span<Vector3d> vectors = stackalloc Vector3d[3];
        if (!scatter.TryGetEigenvectors3x3(values, vectors) || !vectors[2].TryUnitize(out var tangent))
            return false;

        tangent = Orient(tangent);
        var maximumLineDistance = 0.0;
        foreach (var point in points)
            maximumLineDistance = Math.Max(maximumLineDistance, point.OffsetFrom(centroid).Cross(tangent).Length);
        if (!double.IsFinite(maximumLineDistance))
            return false;

        var isLinear = maximumLineDistance <= tolerance;
        if (isLinear || !fitPlane)
        {
            var kind = isLinear ? PointSetKind.Linear : PointSetKind.Scattered;
            fit = new(kind, centroid, radius, maximumLineDistance, new Line3d(centroid, tangent));
            return true;
        }

        if (!vectors[0].TryUnitize(out var normal))
            return false;

        normal = Orient(normal);
        var maximumPlaneDistance = 0.0;
        foreach (var point in points)
            maximumPlaneDistance = Math.Max(maximumPlaneDistance, Math.Abs(point.OffsetFrom(centroid).Dot(normal)));
        if (!double.IsFinite(maximumPlaneDistance))
            return false;

        var planeKind = maximumPlaneDistance <= tolerance ? PointSetKind.Planar : PointSetKind.Scattered;
        fit = new(planeKind, centroid, radius, maximumPlaneDistance, PlaneNormal: normal);
        return true;
    }

    private static DenseMatrix BuildScatterMatrix(ReadOnlySpan<Point3d> points, Point3d center, double radius)
    {
        var xx = 0.0;
        var xy = 0.0;
        var xz = 0.0;
        var yy = 0.0;
        var yz = 0.0;
        var zz = 0.0;
        foreach (var point in points)
        {
            var delta = point.OffsetFrom(center);
            // Radius normalization keeps a small cloud above the absolute threshold of the eigensolver.
            var x = delta.X / radius;
            var y = delta.Y / radius;
            var z = delta.Z / radius;
            xx += x * x;
            xy += x * y;
            xz += x * z;
            yy += y * y;
            yz += y * z;
            zz += z * z;
        }

        return new(3, 3, [xx, xy, xz, xy, yy, yz, xz, yz, zz]);
    }

    private static Vector3d Orient(Vector3d direction)
    {
        var component = direction.X;
        if (Math.Abs(direction.Y) > Math.Abs(component))
            component = direction.Y;
        if (Math.Abs(direction.Z) > Math.Abs(component))
            component = direction.Z;
        return component < 0 ? direction.Scale(-1) : direction;
    }
}
