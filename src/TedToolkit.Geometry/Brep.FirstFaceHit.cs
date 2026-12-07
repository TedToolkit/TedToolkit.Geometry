// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts BrepQuery::first_face_hit in query/brep.rs.

namespace TedToolkit.Geometry;

/// <summary>A transverse or tangent contact with a trimmed B-rep face.</summary>
/// <param name="Face">The supporting face in the queried snapshot.</param>
/// <param name="SurfaceParameters">The parameters of the contact in the face's surface chart.</param>
/// <param name="Point">The evaluated point on the surface.</param>
/// <param name="Distance">The distance along the normalized ray in model units.</param>
public readonly record struct BrepFaceRayHit(BrepFaceId Face, Point2d SurfaceParameters, Point3d Point, double Distance);

public sealed partial class Brep
{
    /// <summary>Finds the nearest trimmed face struck by a forward ray using the body's tolerance.</summary>
    /// <param name="origin">The finite start of the ray.</param>
    /// <param name="direction">A finite nonzero direction, normalized before the search.</param>
    /// <returns>The first face contact, or null when the ray misses.</returns>
    /// <remarks>Sheets are two-sided. Coplanar overlap intervals are skipped. When contacts have
    /// equal distances, the first face in snapshot order is returned. Missing UV trims may be recovered for the query.</remarks>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArithmeticException">Required trim geometry cannot be recovered or the ray search exceeds available precision.</exception>
    public BrepFaceRayHit? FindFirstFaceHit(Point3d origin, Vector3d direction) =>
        PrepareRayQueries().FindFirstFaceHit(origin, direction);

    internal BrepFaceRayHit? FindFirstFaceHit(Point3d origin, Vector3d direction, PreparedBrepRayQueries preparation)
    {
        if (!origin.IsFinite)
            throw new ArgumentException("A finite origin is required.", nameof(origin));
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));

        var ray = new Line3d(origin, unit);
        var bounds = IncludeRayFaceBounds(Bounds3d.Empty);
        var zero = RayEffectiveZero * (1 + origin.MaximumMagnitude);
        var tolerance = 2 * Tolerance;
        if (GetRaySearchLimit(ray, bounds, tolerance + zero) is not { } end)
            return null;

        BrepFaceRayHit? first = null;
        Span<double> stations = stackalloc double[3];
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            var id = new BrepFaceId(i);
            var surface = face.Surface;
            if (face.SurfaceLabel is SphereFaceLabel label &&
                surface.LiesOnAnalyticSupport(new SphereSurface3d(label.Frame, label.Radius)) &&
                new Sphere3d(label.Frame.Origin, label.Radius).TryIntersectLine(ray, stations, out var count, tolerance))
            {
                foreach (var station in stations[..count])
                    if (station >= 0 && station <= end + zero && (first is null || station < first.Value.Distance) &&
                        ReadSphereRayWitness(surface, ray.Evaluate(station), zero) is { } witness &&
                        witness.Distance <= tolerance + zero && preparation.ReadRegion(id).Contains(witness.Parameters, Tolerance, witness.Point))
                        first = new(id, witness.Parameters, witness.Point, station);
                continue;
            }

            var hits = surface.IntersectCurve(ray, tolerance, new(0, end), surface.ActiveSurfaceBounds);
            foreach (var hit in hits.Points)
            {
                var station = ray.ClosestParameterTo(hit.SurfacePoint);
                if (station >= 0 && station <= end + zero && (first is null || station < first.Value.Distance) &&
                    preparation.ReadRegion(id).Contains(hit.SurfaceParameters, Tolerance, hit.SurfacePoint))
                    first = new(id, hit.SurfaceParameters, hit.SurfacePoint, station);
            }
        }
        return first;
    }

    private static SurfacePointDrop? ReadSphereRayWitness(BSplineSurface surface, Point3d point, double roundoff)
    {
        // A pole may have an entire side of equivalent parameters. Resolve exact corner
        // contacts directly so a point drop does not subdivide that family of solutions.
        var bounds = surface.ActiveSurfaceBounds;
        Span<Point2d> corners = [bounds.Min, new(bounds.Min.X, bounds.Max.Y), new(bounds.Max.X, bounds.Min.Y), bounds.Max];
        foreach (var uv in corners)
        {
            var lifted = surface.Evaluate(uv.X, uv.Y);
            var distance = lifted.OffsetFrom(point).Length;
            if (distance <= roundoff)
                return new(uv, lifted, distance, false);
        }
        return surface.TryDropPoint(point, out var drop) ? drop : null;
    }
}
