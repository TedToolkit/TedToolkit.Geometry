// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts polygonal ray hits in intersect/ray_tracer.rs.

namespace TedToolkit.Geometry;

/// <summary>A planar polygon paired with a caller-owned identity.</summary>
/// <typeparam name="T">The type of face identity.</typeparam>
/// <param name="Owner">The identity returned by a query.</param>
/// <param name="Geometry">The polygon boundary and supporting plane.</param>
public readonly record struct PolygonRayFace<T>(T Owner, PolygonFace3d Geometry);

/// <summary>A forward ray contact on a registered polygon face.</summary>
/// <typeparam name="T">The type of face identity.</typeparam>
/// <param name="Owner">The caller's face identity.</param>
/// <param name="FaceIndex">The zero-based index in registration order.</param>
/// <param name="Distance">The distance along the ray in model units.</param>
/// <param name="Point">The contact point on the supporting plane.</param>
/// <param name="Normal">The unit normal oriented by the polygon's outer boundary.</param>
public readonly record struct PolygonRayHit<T>(T Owner, int FaceIndex, double Distance, Point3d Point, Vector3d Normal);

/// <summary>An immutable voxel index for isolated forward ray contacts on planar polygons.</summary>
/// <typeparam name="T">The type of face identity.</typeparam>
public sealed class PolygonRayIndex<T>
{
    private const double EffectiveZero = Line3d.EffectiveZero;
    private readonly VoxelGrid3d<PolygonRayFace<T>> _grid;

    /// <summary>Registers polygon faces in a voxel grid for repeated ray queries.</summary>
    /// <param name="bounds">Finite positive-volume grid bounds enclosing each face extent expanded by twice its tolerance.</param>
    /// <param name="dimensions">The positive cell count along each axis.</param>
    /// <param name="faces">The faces to register in input order.</param>
    /// <exception cref="ArgumentException">The bounds are invalid or fail to enclose a padded face,
    /// or a face entry has no geometry.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The grid dimensions cannot be represented.</exception>
    public PolygonRayIndex(Bounds3d bounds, VoxelIndex dimensions, ReadOnlySpan<PolygonRayFace<T>> faces)
    {
        var elements = new VoxelGridElement<PolygonRayFace<T>>[faces.Length];
        for (var index = 0; index < faces.Length; index++)
            elements[index] = new(GetRegistrationBounds(faces[index], bounds, nameof(faces)), faces[index]);
        _grid = new(bounds, dimensions.X, dimensions.Y, dimensions.Z, elements);
    }

    /// <summary>Finds an isolated forward contact within the supplied distance limit.</summary>
    /// <param name="origin">The finite ray origin.</param>
    /// <param name="direction">A finite direction of length at least 1e-6, normalized for measuring distance.</param>
    /// <param name="maximumDistance">The exclusive upper distance limit in model units, or positive infinity.</param>
    /// <param name="anyHit">Whether to return the first accepted candidate and end the search.</param>
    /// <returns>The nearest contact by default, or null if no eligible face is hit.</returns>
    /// <remarks>Both sides of a face are eligible. A ray lying in a face plane has no isolated contact.
    /// Equal nearest distances keep the first accepted candidate.</remarks>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance limit is negative or NaN.</exception>
    /// <exception cref="ArithmeticException">A required ray walk distance exceeds double precision.</exception>
    public PolygonRayHit<T>? FindHit(Point3d origin, Vector3d direction,
        double maximumDistance = double.PositiveInfinity, bool anyHit = false)
    {
        if (!(maximumDistance >= 0))
            throw new ArgumentOutOfRangeException(nameof(maximumDistance));
        var walk = _grid.BeginRayTraversal(origin, direction);
        if (walk is null)
            return null;

        var line = walk.Line;
        var best = maximumDistance;
        PolygonRayHit<T>? result = null;
        while (walk.TryMoveNext(out var candidates, best))
        {
            foreach (var candidate in candidates)
            {
                var hit = FindFaceHit(candidate.Value, candidate.ElementIndex, line, best);
                if (hit is not { } value)
                    continue;
                best = value.Distance;
                result = value;
                if (anyHit)
                    return result;
            }
            if (best < walk.EntryDistance)
                break;
        }
        return result;
    }

    internal static Bounds3d GetRegistrationBounds(PolygonRayFace<T> face, Bounds3d bounds, string parameter)
    {
        if (face.Geometry is null)
            throw new ArgumentException("Each face must have polygon geometry.", parameter);
        // Cover the possible projection of the supplied vertices and the boundary tolerance.
        var padded = face.Geometry.Bounds.Expand(2 * face.Geometry.Tolerance);
        if (!padded.IsContainedBy(bounds))
            throw new ArgumentException("Grid bounds must contain the padded face bounds.", nameof(bounds));
        return padded;
    }

    internal static PolygonRayHit<T>? FindFaceHit(PolygonRayFace<T> face, int elementIndex, Line3d line, double maximumDistance)
    {
        var plane = face.Geometry.Plane;
        var denominator = line.Direction.Dot(plane.Normal);
        var parallelTolerance = EffectiveZero * line.Direction.MaximumMagnitude + Line3d.SquaredZero;
        if (Math.Abs(denominator) < parallelTolerance)
            return null;
        var relative = line.Origin.OffsetFrom(plane.Origin);
        var station = -relative.Dot(plane.Normal) / denominator;
        var distance = Math.Max(0, station);
        if (!(station > -EffectiveZero && distance < maximumDistance) ||
            !face.Geometry.ContainsProjection(relative.Add(line.Direction.Scale(station))))
            return null;
        var point = line.Evaluate(station);
        if (!point.IsFinite)
            throw new ArithmeticException("The ray contact exceeds double precision.");
        return new(face.Owner, elementIndex, distance, point, plane.Normal);
    }
}
