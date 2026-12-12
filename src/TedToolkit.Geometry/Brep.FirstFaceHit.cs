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
    /// <remarks>Sheets are two-sided. A ray along a face's surface can hit its boundary. When contacts have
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
        List<BrepFace>? overlappingFaces = null;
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
            if (!hits.Overlaps.IsEmpty)
                (overlappingFaces ??= []).Add(face);
            foreach (var hit in hits.Points)
            {
                var station = ray.ClosestParameterTo(hit.SurfacePoint);
                if (station >= 0 && station <= end + zero && (first is null || station < first.Value.Distance) &&
                    preparation.ReadRegion(id).Contains(hit.SurfaceParameters, Tolerance, hit.SurfacePoint))
                    first = new(id, hit.SurfaceParameters, hit.SurfacePoint, station);
            }
        }
        return overlappingFaces is null ? first :
            FindFirstOverlappingFaceBoundary(ray, end, tolerance, zero, overlappingFaces, first, preparation);
    }

    // TopologySolver::point_curve and its vertex solve contribute ray stations even when
    // the supporting face only has an overlap. first_face_hit assigns each station to the
    // faces of the lowest-dimensional entity there, then reads the winning surface's UV.
    private BrepFaceRayHit? FindFirstOverlappingFaceBoundary(Line3d ray, double end, double tolerance, double zero,
        List<BrepFace> faces, BrepFaceRayHit? first, PreparedBrepRayQueries preparation)
    {
        var edges = new HashSet<BrepEdgeId>();
        var vertices = new HashSet<BrepVertexId>();
        foreach (var face in faces)
        foreach (var loopId in face.Loops)
        {
            var loop = GetLoop(loopId);
            if (loop.Vertex is { } point)
                vertices.Add(point);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.SingularVertex is { } singular)
                    vertices.Add(singular);
                if (trim.Edge is not { } edge || !edges.Add(edge))
                    continue;
                var spatial = GetEdge(edge);
                if (spatial.StartVertex is { } start)
                    vertices.Add(start);
                if (spatial.EndVertex is { } finish)
                    vertices.Add(finish);
            }
        }

        var contacts = new List<RayContact>();
        var limit = first?.Distance ?? end;
        foreach (var vertex in vertices)
        {
            var position = GetVertex(vertex).Point;
            var projection = ray.ClosestPointTo(position);
            if (projection.Parameter >= 0 && projection.Parameter <= limit && projection.Distance <= tolerance)
                contacts.Add(new(new(BrepRayHitKind.Vertex, vertex.Index, position, projection.Parameter)));
        }
        var options = new SpatialDirectedPointSearchOptions(SpatialDirectedPointQuery.Ray, tolerance, MaximumDistance: limit);
        foreach (var edge in edges)
        {
            var spatial = GetEdge(edge);
            if (ClearanceSearch.TryGetCurveBounds(spatial.Curve, spatial.Interval, out var bound) &&
                !MayMeetFaceRayBox(ray, limit, bound, tolerance))
                continue;
            var spline = BrepCurveGeometry.ToBoundedSpline(spatial, Math.Max(tolerance / 4, RayEffectiveZero));
            CollectRayEdge(edge, ray, limit, spline, options, contacts);
        }

        foreach (var contact in contacts.OrderBy(contact => contact.Hit.Distance))
        {
            var station = contact.Hit.Distance;
            if (first is { } prior && station > prior.Distance)
                break;
            var onRay = ray.Evaluate(station);
            var boundary = FindPointBoundary(onRay, Tolerance, 0, preparation);
            var vertex = boundary?.Vertex ?? (boundary is null ? contact.Hit.Vertex : null);
            var edge = boundary?.Edge ?? (boundary is null ? contact.Hit.Edge : null);
            if (vertex is { } atVertex)
            {
                foreach (var face in ReadRayVertexIncidence(atVertex).Faces)
                    TryFace(face);
            }
            else if (edge is { } atEdge)
            {
                foreach (var use in GetRadialEdgeUses(atEdge))
                    TryFace(use.Face);
            }
            else if (boundary?.Face is { } atFace)
                TryFace(atFace);

            void TryFace(BrepFaceId id)
            {
                if (first is { } best && station == best.Distance && id.Index >= best.Face.Index)
                    return;
                var face = GetFace(id);
                var surface = face.Surface;
                var witness = face.SurfaceLabel is SphereFaceLabel ? ReadSphereRayWitness(surface, onRay, zero) :
                    surface.TryDropPoint(onRay, out var closest) ? closest : (SurfacePointDrop?)null;
                if (witness is { } found)
                    first = new(id, found.Parameters, found.Point, station);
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
