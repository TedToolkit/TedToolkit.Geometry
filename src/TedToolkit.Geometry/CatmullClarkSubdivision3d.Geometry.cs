// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/form_subdivision.rs.

using System.Diagnostics.CodeAnalysis;
using System.Collections.Immutable;
using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Coordinates and normals of a ruled wall extended from a sampled trim.</summary>
/// <param name="Top">Translated stations in their original order.</param>
/// <param name="ReversedNormals">Unit strip normals in reverse station order.</param>
/// <param name="StartControl">The translated starting endpoint control.</param>
/// <param name="EndControl">The translated ending endpoint control.</param>
public sealed record SubdivisionTrimWall3d(ImmutableArray<Point3d> Top, ImmutableArray<Vector3d> ReversedNormals,
    Point3d StartControl, Point3d EndControl);

public static partial class CatmullClarkSubdivision3d
{
    private const double MinimumEditDisplacement = 1e-9;
    private const double MaximumEditCoordinate = 100_000;

    /// <summary>Computes the centroid in the supplied summation order.</summary>
    /// <returns>True for one through 600,000 finite points whose centroid is finite.</returns>
    public static bool TryGetCentroid(ReadOnlySpan<Point3d> points, out Point3d centroid)
    {
        centroid = default;
        if (points.Length is < 1 or > MaximumStepControls)
            return false;
        Vector3d sum = default;
        foreach (var point in points)
        {
            if (!point.IsFinite)
                return false;
            sum = sum.Add(point.OffsetFrom(default));
        }
        var result = sum.Divide(points.Length).AsPoint();
        if (!result.IsFinite)
            return false;
        centroid = result;
        return true;
    }

    /// <summary>Checks for a finite extrusion displacement of at least 1e-9.</summary>
    public static bool IsExtrusionDisplacement(Vector3d displacement) =>
        displacement.IsFinite && displacement.Length >= MinimumEditDisplacement;

    /// <summary>Evaluates the limit of a vertex on a boundary or two permanent creases.</summary>
    public static Point3d GetCreaseLimit(Point3d point, Point3d first, Point3d second) =>
        point.OffsetFrom(default).Scale(4).Add(first.OffsetFrom(default)).Add(second.OffsetFrom(default)).Divide(6).AsPoint();

    /// <summary>Evaluates the limit of a smooth quad fan from ordered radial and opposite controls.</summary>
    /// <param name="point">The center vertex of the fan.</param>
    /// <param name="neighbors">One radial neighbor per valence, in edge order.</param>
    /// <param name="diagonals">One opposite control per incident quad, in face order.</param>
    /// <param name="limit">The finite limit on success.</param>
    public static bool TryGetSmoothLimit(Point3d point, ReadOnlySpan<Point3d> neighbors, ReadOnlySpan<Point3d> diagonals, out Point3d limit)
    {
        limit = default;
        if (neighbors.Length is < 1 or > 64 || neighbors.Length != diagonals.Length)
            return false;
        Vector3d radialSum = default;
        Vector3d oppositeSum = default;
        foreach (var neighbor in neighbors)
            radialSum = radialSum.Add(neighbor.OffsetFrom(default));
        foreach (var opposite in diagonals)
            oppositeSum = oppositeSum.Add(opposite.OffsetFrom(default));
        var n = (double)neighbors.Length;
        var result = point.OffsetFrom(default).Scale(n * n).Add(radialSum.Scale(4)).Add(oppositeSum).Divide(n * (n + 5)).AsPoint();
        if (!result.IsFinite)
            return false;
        limit = result;
        return true;
    }

    /// <summary>Compares successive limit estimates at a relative tolerance with a unit scale floor.</summary>
    public static bool HasLimitConverged(Point3d current, Point3d previous) =>
        current.OffsetFrom(previous).Length < 1e-12 * Math.Max(1, current.OffsetFrom(default).Length);

    /// <summary>Converts a regular uniform cubic span to a bicubic Bézier surface.</summary>
    /// <param name="controls">Sixteen finite uniform spline controls, with V varying fastest.</param>
    /// <param name="patch">The Bézier patch on the unit square on success.</param>
    public static bool TryCreateRegularBezierPatch(ReadOnlySpan<Point3d> controls, [NotNullWhen(true)] out BSplineSurface? patch)
    {
        patch = null;
        if (controls.Length != 16)
            return false;
        ReadOnlySpan<double> weights = [1, 4, 1, 0, 0, 4, 2, 0, 0, 2, 4, 0, 0, 1, 4, 1];
        Span<Point3d> result = stackalloc Point3d[16];
        for (var v = 0; v < 4; v++)
        for (var u = 0; u < 4; u++)
        {
            Vector3d point = default;
            for (var j = 0; j < 4; j++)
            for (var i = 0; i < 4; i++)
                point = point.Add(controls[4 * i + j].OffsetFrom(default).Scale(weights[4 * u + i] * weights[4 * v + j] / 36));
            result[4 * u + v] = point.AsPoint();
            if (!result[4 * u + v].IsFinite)
                return false;
        }
        ReadOnlySpan<double> knots = [0, 0, 0, 0, 1, 1, 1, 1];
        patch = new(3, 3, result, knots, knots);
        return true;
    }

    /// <summary>Projects a displacement onto the coordinate plane normal to the given world axis.</summary>
    /// <returns>True for a finite nonzero tangential displacement and an axis index from zero through two.</returns>
    public static bool TryGetMirrorTangent(Vector3d displacement, int axis, out Vector3d tangent)
    {
        tangent = default;
        if ((uint)axis > 2 || !displacement.IsFinite)
            return false;
        var projected = new Vector3d(axis == 0 ? 0 : displacement.X, axis == 1 ? 0 : displacement.Y, axis == 2 ? 0 : displacement.Z);
        if (!IsExtrusionDisplacement(projected))
            return false;
        tangent = projected;
        return true;
    }

    /// <summary>Checks whether a ruled trim wall displacement fits the editing extent.</summary>
    public static bool IsTrimWallDisplacement(Vector3d displacement) =>
        IsExtrusionDisplacement(displacement) && displacement.MaximumMagnitude <= 2 * MaximumEditCoordinate;

    /// <summary>Adds an editing offset and returns the new displacement if it fits the trim wall extent.</summary>
    public static bool TryMoveTrimWall(Vector3d displacement, Vector3d offset, out Vector3d moved)
    {
        var result = displacement.Add(offset);
        var valid = IsTrimWallDisplacement(result);
        moved = valid ? result : default;
        return valid;
    }

    /// <summary>Builds the ruled wall data of an ordered sequence of trim stations.</summary>
    /// <param name="stations">Between two and one million points in boundary order.</param>
    /// <param name="endpoints">The original logical endpoints of the wall.</param>
    /// <param name="displacement">The finite, nonzero wall displacement.</param>
    /// <param name="wall">The translated stations, endpoint controls, and reverse-order strip normals on success.</param>
    public static bool TryCreateTrimWall(ReadOnlySpan<Point3d> stations, LineSegment3d endpoints, Vector3d displacement,
        [NotNullWhen(true)] out SubdivisionTrimWall3d? wall)
    {
        wall = null;
        if (stations.Length is < 2 or > 1_000_000 || !IsTrimWallDisplacement(displacement) ||
            !FormControlCage3d.TryDisplaceControl(endpoints.Start, displacement, out var start) ||
            !FormControlCage3d.TryDisplaceControl(endpoints.End, displacement, out var end))
            return false;
        var top = new Point3d[stations.Length];
        for (var i = 0; i < stations.Length; i++)
        {
            var point = stations[i];
            if (!point.IsFinite || point.MaximumMagnitude > MaximumEditCoordinate ||
                !FormControlCage3d.TryDisplaceControl(point, displacement, out top[i]))
                return false;
        }
        var normals = new Vector3d[stations.Length];
        for (var i = 0; i < normals.Length; i++)
        {
            var after = stations.Length - 1 - Math.Max(i - 1, 0);
            var before = Math.Max(0, stations.Length - 2 - i);
            if (!TryNormalizeSubdivisionNormal(stations[before].OffsetFrom(stations[after]).Cross(displacement), out normals[i]))
                return false;
        }
        wall = new(ImmutableCollectionsMarshal.AsImmutableArray(top), ImmutableCollectionsMarshal.AsImmutableArray(normals), start, end);
        return true;
    }

    internal static bool TryNormalizeSubdivisionNormal(Vector3d vector, out Vector3d normal)
    {
        var length = Math.Sqrt(vector.LengthSquared);
        var valid = length > MinimumEditDisplacement && double.IsFinite(length);
        normal = valid ? vector.Divide(length) : default;
        return valid;
    }
}
