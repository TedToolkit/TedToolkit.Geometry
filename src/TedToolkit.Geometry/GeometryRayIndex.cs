// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mixed geometry path of RayTracer::fire_ray in intersect/ray_tracer.rs.

namespace TedToolkit.Geometry;

/// <summary>An isolated ray contact on a spline patch or a planar polygon.</summary>
/// <typeparam name="T">The caller's geometry identity.</typeparam>
/// <param name="Owner">The identity of the hit geometry.</param>
/// <param name="ElementIndex">The zero-based index in the combined registration order.</param>
/// <param name="Distance">The distance from the ray origin in model units.</param>
/// <param name="SurfaceParameters">The original spline UV coordinates, or null for a polygon.</param>
/// <param name="Point">The position of the contact on the geometry.</param>
/// <param name="Normal">The oriented unit polygon normal or the spline normal returned by the selected patch search.</param>
public readonly record struct GeometryRayHit<T>(T Owner, int ElementIndex, double Distance,
    Point2d? SurfaceParameters, Point3d Point, Vector3d Normal);

/// <summary>An immutable voxel index of spline patches and planar polygons.</summary>
/// <typeparam name="T">The caller's geometry identity.</typeparam>
public sealed class GeometryRayIndex<T>
{
    private readonly VoxelGrid3d<int> _grid;
    private readonly SurfaceGridPatch<T>[] _surfaces;
    private readonly PolygonRayFace<T>[] _polygons;
    private readonly Func<SurfaceGridPatch<T>, Point2d, bool>? _trimAccepts;

    /// <summary>Registers spline patches and polygons in a single voxel grid.</summary>
    /// <param name="bounds">Finite positive-volume bounds enclosing the padded registrations.</param>
    /// <param name="dimensions">The positive cell count along each axis.</param>
    /// <param name="surfaces">Spline patches and their enclosing registration boxes, copied in input order.</param>
    /// <param name="polygons">Polygon faces, copied in input order and registered after the spline patches.</param>
    /// <exception cref="ArgumentException">A registration is missing geometry or has invalid bounds.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The dimensions exceed the supported cell count.</exception>
    public GeometryRayIndex(Bounds3d bounds, VoxelIndex dimensions,
        ReadOnlySpan<VoxelGridElement<SurfaceGridPatch<T>>> surfaces, ReadOnlySpan<PolygonRayFace<T>> polygons)
        : this(bounds, dimensions, surfaces, polygons, null) { }

    internal GeometryRayIndex(Bounds3d bounds, VoxelIndex dimensions,
        ReadOnlySpan<VoxelGridElement<SurfaceGridPatch<T>>> surfaces, ReadOnlySpan<PolygonRayFace<T>> polygons,
        Func<SurfaceGridPatch<T>, Point2d, bool>? trimAccepts)
    {
        _trimAccepts = trimAccepts;
        _surfaces = new SurfaceGridPatch<T>[surfaces.Length];
        _polygons = polygons.ToArray();
        var registrations = new VoxelGridElement<int>[checked(surfaces.Length + polygons.Length)];
        for (var index = 0; index < surfaces.Length; index++)
        {
            var (box, patch) = surfaces[index];
            if (patch.Surface is null || !patch.Bounds.IsContainedBy(box) || !box.IsContainedBy(bounds))
                throw new ArgumentException("A spline patch and its bounds must be enclosed by the grid.", nameof(surfaces));
            _surfaces[index] = patch;
            registrations[index] = new(box, index);
        }
        for (var index = 0; index < polygons.Length; index++)
        {
            var elementIndex = surfaces.Length + index;
            var box = PolygonRayIndex<T>.GetRegistrationBounds(_polygons[index], bounds, nameof(polygons));
            registrations[elementIndex] = new(box, elementIndex);
        }
        _grid = new(bounds, dimensions.X, dimensions.Y, dimensions.Z, registrations);
    }

    /// <summary>Finds an isolated forward contact over both geometry types in one ray walk.</summary>
    /// <param name="origin">The finite ray origin.</param>
    /// <param name="direction">A finite direction of length at least 1e-6, normalized for measuring distance.</param>
    /// <param name="maximumDistance">The exclusive upper distance in model units, or positive infinity.</param>
    /// <param name="tolerance">The finite nonnegative spline intersection tolerance in model units.</param>
    /// <param name="anyHit">Whether to stop at the first accepted candidate.</param>
    /// <param name="excludedElementIndex">A single registered element to skip, or null to consider every element.</param>
    /// <param name="acceptSurface">An optional predicate on a spline patch and its candidate UV coordinates.</param>
    /// <param name="surfaceSearch">The patch search algorithm and seeded convergence settings for spline surfaces.</param>
    /// <returns>The nearest accepted contact by default, or null if no geometry is hit.</returns>
    /// <remarks>Equal distances keep the first accepted candidate. Polygon tolerance comes from each
    /// face. The seeded spline search can return a local witness on a continuous overlap.</remarks>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A distance, tolerance, excluded index, or search setting is invalid.</exception>
    /// <exception cref="ArithmeticException">A required geometric query exceeds double precision.</exception>
    public GeometryRayHit<T>? FindHit(Point3d origin, Vector3d direction,
        double maximumDistance = double.PositiveInfinity, double tolerance = 1e-4, bool anyHit = false,
        int? excludedElementIndex = null, Func<SurfaceGridPatch<T>, Point2d, bool>? acceptSurface = null,
        SurfaceRaySearchOptions surfaceSearch = default)
    {
        if (!(maximumDistance >= 0))
            throw new ArgumentOutOfRangeException(nameof(maximumDistance));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        surfaceSearch.Validate();
        if (excludedElementIndex is { } excluded && (uint)excluded >= (uint)_grid.Elements.Length)
            throw new ArgumentOutOfRangeException(nameof(excludedElementIndex));
        var walk = _grid.BeginRayTraversal(origin, direction);
        if (walk is null)
            return null;

        var line = walk.Line;
        if (_trimAccepts is { } trim)
        {
            var requested = acceptSurface;
            acceptSurface = requested is null ? trim : (patch, uv) => trim(patch, uv) && requested(patch, uv);
        }
        var best = maximumDistance;
        GeometryRayHit<T>? result = null;
        while (walk.TryMoveNext(out var candidates, best))
        {
            foreach (var candidate in candidates)
            {
                var index = candidate.Value;
                if (index == excludedElementIndex)
                    continue;
                if (index < _surfaces.Length)
                {
                    var hit = SurfaceGridRayQueries.FindPatchHit(_surfaces[index], index, line, candidate.Distances,
                        best, tolerance, acceptSurface, surfaceSearch);
                    if (hit is not { } surface)
                        continue;
                    result = new(surface.Owner, index, surface.Distance, surface.SurfaceParameters, surface.Point, surface.Normal);
                    best = surface.Distance;
                }
                else
                {
                    var hit = PolygonRayIndex<T>.FindFaceHit(_polygons[index - _surfaces.Length], index, line, best);
                    if (hit is not { } polygon)
                        continue;
                    result = new(polygon.Owner, index, polygon.Distance, null, polygon.Point, polygon.Normal);
                    best = polygon.Distance;
                }
                if (anyHit)
                    return result;
            }
            if (best < walk.EntryDistance)
                break;
        }
        return result;
    }
}
