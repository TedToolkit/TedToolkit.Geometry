// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the spline surface path of RayTracer::fire_ray in intersect/ray_tracer.rs.

namespace TedToolkit.Geometry;

/// <summary>A ray hit on a registered spline surface patch.</summary>
/// <typeparam name="T">The caller's surface identity.</typeparam>
/// <param name="Owner">The identity of the hit surface.</param>
/// <param name="ElementIndex">The grid element containing the hit patch.</param>
/// <param name="Distance">The distance from the origin along the ray in model units.</param>
/// <param name="SurfaceParameters">The parameters on the original surface.</param>
/// <param name="Point">The spatial point evaluated on the surface.</param>
/// <param name="Normal">The oriented cross product of the surface partials, or the recovered unit normal after a seeded fallback.</param>
public readonly record struct SurfaceGridRayHit<T>(T Owner, int ElementIndex, double Distance,
    Point2d SurfaceParameters, Point3d Point, Vector3d Normal);

/// <summary>Chooses how to search a spline patch for a ray contact.</summary>
public enum SurfaceRaySearchMode
{
    /// <summary>Searches the bounded patch for isolated contacts.</summary>
    Complete,

    /// <summary>Refines midpoint, corner, and near-tangent seeds using the local ray solver.</summary>
    Seeded,
}

/// <summary>Controls the local or complete search of registered spline patches.</summary>
/// <param name="Mode">The patch search algorithm.</param>
/// <param name="Accuracy">The nonnegative finite convergence distance for the seeded search.
/// Values at or below 1e-13 use a scale-dependent distance.</param>
public readonly record struct SurfaceRaySearchOptions(SurfaceRaySearchMode Mode = SurfaceRaySearchMode.Complete, double Accuracy = 0)
{
    internal void Validate()
    {
        if (Mode is not (SurfaceRaySearchMode.Complete or SurfaceRaySearchMode.Seeded))
            throw new ArgumentOutOfRangeException(nameof(Mode));
        if (!(Accuracy >= 0 && double.IsFinite(Accuracy)))
            throw new ArgumentOutOfRangeException(nameof(Accuracy));
    }
}

/// <summary>Finds nearest isolated intersections on spline patches registered in a voxel grid.</summary>
public static partial class SurfaceGridRayQueries
{
    private const double EffectiveZero = 1e-12;

    /// <summary>Finds the nearest isolated spline-patch hit in a forward ray walk.</summary>
    /// <typeparam name="T">The caller's surface identity.</typeparam>
    /// <param name="grid">The prepared patch grid.</param>
    /// <param name="origin">The finite starting point.</param>
    /// <param name="direction">The ray direction, normalized for measuring distance.</param>
    /// <param name="maximumDistance">The exclusive upper distance limit, or positive infinity.</param>
    /// <param name="tolerance">The finite nonnegative intersection tolerance in model units.</param>
    /// <param name="accept">An optional predicate checking a hit's patch and UV coordinates, for example against a face trim.</param>
    /// <param name="search">The patch search algorithm and seeded convergence settings.</param>
    /// <returns>The nearest accepted hit, or null if the walk finds none.</returns>
    /// <remarks>Use enclosing registration boxes that cover the patches and the desired spatial padding.
    /// Equal distances keep the first accepted hit. The seeded search can return a local witness on a continuous overlap.</remarks>
    /// <exception cref="ArgumentNullException">The grid is null.</exception>
    /// <exception cref="ArgumentException">The ray origin or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A distance, tolerance, or search setting is invalid.</exception>
    /// <exception cref="ArithmeticException">A required geometric query exceeds the available precision.</exception>
    public static SurfaceGridRayHit<T>? FindNearestSurfaceHit<T>(this VoxelGrid3d<SurfaceGridPatch<T>> grid,
        Point3d origin, Vector3d direction, double maximumDistance = double.PositiveInfinity, double tolerance = 1e-4,
        Func<SurfaceGridPatch<T>, Point2d, bool>? accept = null, SurfaceRaySearchOptions search = default)
    {
        ArgumentNullException.ThrowIfNull(grid);
        if (!(maximumDistance >= 0))
            throw new ArgumentOutOfRangeException(nameof(maximumDistance));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        search.Validate();
        var walk = grid.BeginRayTraversal(origin, direction);
        if (walk is null)
            return null;
        var line = walk.Line;
        var best = maximumDistance;
        SurfaceGridRayHit<T>? result = null;
        while (walk.TryMoveNext(out var candidates, best))
        {
            foreach (var candidate in candidates)
            {
                var hit = FindPatchHit(candidate.Value, candidate.ElementIndex, line, candidate.Distances,
                    best, tolerance, accept, search);
                if (hit is not { } value)
                    continue;
                best = value.Distance;
                result = value;
            }
            if (best < walk.EntryDistance)
                break;
        }
        return result;
    }

    internal static SurfaceGridRayHit<T>? FindPatchHit<T>(SurfaceGridPatch<T> patch, int elementIndex, Line3d line,
        ParameterInterval interval, double maximumDistance, double tolerance, Func<SurfaceGridPatch<T>, Point2d, bool>? accept,
        SurfaceRaySearchOptions search)
    {
        var min = Math.Max(0, interval.Min);
        var max = Math.Min(maximumDistance, interval.Max);
        if (min > max)
            return null;
        if (search.Mode == SurfaceRaySearchMode.Seeded)
            return FindSeededPatchHit(patch, elementIndex, line, new(min, max), maximumDistance, tolerance, accept, search.Accuracy);
        var intersections = patch.Surface.IntersectCurve(line, tolerance, new(min, max), patch.ParameterBounds);
        var best = maximumDistance;
        SurfaceGridRayHit<T>? result = null;
        foreach (var contact in intersections.Points)
        {
            var station = line.ClosestParameterTo(contact.SurfacePoint);
            var distance = Math.Max(0, station);
            if (!(station >= -EffectiveZero && distance < best) ||
                contact.Distance > tolerance || accept is not null && !accept(patch, contact.SurfaceParameters))
                continue;
            var uv = contact.SurfaceParameters;
            var (_, du, dv) = patch.Surface.EvaluateWithDerivatives(uv.X, uv.Y, contact.SurfaceUSide, contact.SurfaceVSide);
            var normal = du.Cross(dv);
            if (!normal.IsFinite)
                throw new ArithmeticException("The hit normal exceeds double precision.");
            best = distance;
            result = new(patch.Owner, elementIndex, best, uv, contact.SurfacePoint, normal);
        }
        return result;
    }
}
