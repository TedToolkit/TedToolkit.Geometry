// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmBrep::RayIntersection and the SmTopologySolver point and ray selection, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A face witness for a B-rep ray or point contact.</summary>
/// <param name="Face">The supporting face in the queried snapshot.</param>
/// <param name="SurfaceParameters">The U and V parameters of the witness on that face.</param>
/// <param name="Point">The position evaluated on the supporting surface.</param>
/// <param name="OutwardNormal">The unit normal oriented using the face side in the exterior region.</param>
/// <param name="RayParameter">The parameter measured from the original ray origin using the supplied direction, or null for a point query.</param>
/// <param name="ReportedParameter">The parameter from the stepped origin minus twice the body tolerance, as returned by SMLib.
/// This value is null for a point query.</param>
public readonly record struct BrepRayFaceIntersection(BrepFaceId Face, Point2d SurfaceParameters, Point3d Point,
    Vector3d OutwardNormal, double? RayParameter, double? ReportedParameter);

public sealed partial class Brep
{
    /// <summary>Finds face witnesses at the first ray contact or at a queried point.</summary>
    /// <param name="point">The original ray origin or the point to query.</param>
    /// <param name="direction">A finite nonzero ray direction, or null for a point query. Its magnitude determines the ray parameter scale.</param>
    /// <param name="stepOff">A signed offset in ray parameter units, applied to the search origin. A point query ignores this value.</param>
    /// <param name="tolerance">The nonnegative finite zone tolerance in model units.</param>
    /// <param name="bodyTolerance">The nonnegative finite body tolerance used for support contacts and the SMLib parameter convention.</param>
    /// <returns>Face witnesses, ordered by proximity and then face ID. A miss returns an empty array.</returns>
    /// <remarks>A ray retains faces tied at the first contact. A point retains qualifying face contacts within
    /// tolerance. When no face directly qualifies, a contacted edge or vertex can supply an incident face.</remarks>
    /// <exception cref="ArgumentException">The point or ray direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The step or a tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">Required trims cannot be recovered or the search exceeds the available precision.</exception>
    public BrepRayFaceIntersection[] RayIntersection(Point3d point, Vector3d? direction = null, double stepOff = 0,
        double tolerance = RayDefaultTolerance, double bodyTolerance = RayDefaultTolerance)
    {
        if (!point.IsFinite)
            throw new ArgumentException("A finite query point is required.", nameof(point));
        if (!double.IsFinite(stepOff))
            throw new ArgumentOutOfRangeException(nameof(stepOff));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (!(bodyTolerance >= 0 && double.IsFinite(tolerance + bodyTolerance) && double.IsFinite(2 * bodyTolerance)))
            throw new ArgumentOutOfRangeException(nameof(bodyTolerance));

        var preparation = PrepareRayQueries();
        if (direction is not { } rayDirection)
            return MakeFaceWitnesses(CollectPointContacts(point, tolerance, bodyTolerance, preparation), preparation);
        if (!rayDirection.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));
        var start = point.Along(rayDirection, stepOff);
        if (!start.IsFinite)
            throw new ArithmeticException("The stepped ray origin exceeds double precision.");

        var scale = rayDirection.MaximumMagnitude;
        var speed = rayDirection.Divide(scale).Length;
        var ray = new Line3d(start, unit);
        var (bounds, edges, _) = PrepareRaySearch(tolerance, preparation);
        var zero = RayEffectiveZero * (1 + start.MaximumMagnitude);
        var end = GetRaySearchLimit(ray, bounds, tolerance + bodyTolerance + zero);
        if (end is not { } distance)
            return [];

        var candidates = new List<RayContact>();
        CollectRayVertices(ray, distance, tolerance, candidates);
        CollectRayEdges(ray, distance, tolerance, edges, candidates);
        CollectRayFaces(ray, distance, tolerance + bodyTolerance, tolerance, candidates, preparation);
        if (candidates.Count == 0)
            return [];
        var first = candidates.Min(candidate => candidate.Hit.Distance);
        var stationTolerance = Math.Max(tolerance, 2 * bodyTolerance);
        candidates.RemoveAll(candidate => (candidate.Hit.Distance - first) / speed / scale > stationTolerance);
        return MakeFaceWitnesses(candidates, preparation, scale, speed, stepOff, bodyTolerance);
    }

    private List<RayContact> CollectPointContacts(Point3d point, double tolerance, double bodyTolerance, PreparedBrepRayQueries preparation)
    {
        var contacts = new List<RayContact>();
        CollectPointFaceContacts(point, tolerance, bodyTolerance, contacts, preparation);
        if (contacts.Count == 0)
        {
            CollectPointVertexContacts(point, tolerance, contacts);
            CollectPointEdgeContacts(point, tolerance, contacts);
        }
        return contacts;
    }

    private void CollectPointFaceContacts(Point3d point, double tolerance, double bodyTolerance, List<RayContact> contacts,
        PreparedBrepRayQueries preparation, int[]? candidates = null)
    {
        var options = new SurfacePointSearchOptions(SurfacePointQuery.Intersect, tolerance + bodyTolerance);
        for (var index = 0; index < (candidates?.Length ?? _faces.Length); index++)
        {
            var i = candidates?[index] ?? index;
            var face = _faces[i];
            var surface = face.Surface;
            foreach (var hit in surface.SolvePoint(point, options))
            {
                var uv = hit.Parameters.Min;
                if (preparation.ReadRegion(new(i)).Contains(uv, tolerance, hit.Point))
                    contacts.Add(new(new(BrepRayHitKind.Face, i, hit.Point, hit.Distance), uv));
            }
        }
    }

    private void CollectPointVertexContacts(Point3d point, double tolerance, List<RayContact> contacts, int[]? candidates = null)
    {
        for (var index = 0; index < (candidates?.Length ?? _vertices.Length); index++)
        {
            var i = candidates?[index] ?? index;
            var position = _vertices[i].Point;
            var distance = position.OffsetFrom(point).Length;
            if (distance <= tolerance)
                contacts.Add(new(new(BrepRayHitKind.Vertex, i, position, distance)));
        }
    }

    private void CollectPointEdgeContacts(Point3d point, double tolerance, List<RayContact> contacts, int[]? candidates = null)
    {
        var edgeOptions = new CurvePointSearchOptions(CurvePointQuery.Intersect, tolerance);
        for (var index = 0; index < (candidates?.Length ?? _edges.Length); index++)
        {
            var i = candidates?[index] ?? index;
            var edge = _edges[i];
            foreach (var hit in BrepCurveGeometry.SolvePoint(edge, point, edgeOptions))
                contacts.Add(new(new(BrepRayHitKind.Edge, i, hit.Point, hit.Distance), EdgeParameter: hit.Parameters.Min, EdgeSide: hit.Side));
        }
    }

    private BrepRayFaceIntersection[] MakeFaceWitnesses(List<RayContact> contacts, PreparedBrepRayQueries preparation,
        double directionScale = 0, double directionSpeed = 1, double stepOff = 0, double bodyTolerance = 0)
    {
        if (contacts.Count == 0)
            return [];
        var direct = contacts.Any(contact => contact.Hit.Face.HasValue);
        var isRay = directionScale > 0;
        if (direct)
            contacts = ResolveSingularFaceContacts(contacts, isRay);
        var witnesses = new List<BrepRayFaceIntersection>();
        var exteriorSides = new bool[_faces.Length];
        foreach (var shell in _shells)
            if (GetRegion(shell.Region).IsExterior)
                foreach (var side in shell.Faces)
                    if (!side.IsReversed)
                        exteriorSides[side.Face.Index] = true;

        foreach (var contact in contacts.OrderBy(contact => contact.Hit.Distance)
            .ThenBy(contact => contact.Hit.Face?.Index).ThenBy(contact => contact.Parameters.X).ThenBy(contact => contact.Parameters.Y))
        {
            RayContact? faceContact = direct ? contact : FindIncidentFace(contact, preparation);
            if (faceContact is not { } hit)
                break;

            var face = hit.Hit.Face!.Value;
            var surface = GetFace(face).Surface;
            if (direct && witnesses.Any(other => other.Face == face && SameFaceLocation(surface, hit, other, isRay)))
                continue;
            var uv = hit.Parameters;
            if (!surface.TryEvaluateNormal(uv.X, uv.Y, out var normal, hit.USide, hit.VSide))
                throw new ArithmeticException("A contacted face has no resolvable normal.");
            if (!exteriorSides[face.Index])
                normal = normal.Scale(-1);

            double? parameter = null;
            double? reported = null;
            if (isRay)
            {
                var fromStep = contact.Hit.Distance / directionSpeed / directionScale;
                parameter = fromStep + stepOff;
                reported = fromStep - 2 * bodyTolerance;
                if (!double.IsFinite(parameter.Value) || !double.IsFinite(reported.Value))
                    throw new ArithmeticException("The ray contact parameter exceeds double precision.");
            }
            witnesses.Add(new(face, uv, hit.Hit.Point, normal, parameter, reported));
        }
        return witnesses.ToArray();
    }

    private List<RayContact> ResolveSingularFaceContacts(List<RayContact> contacts, bool isRay)
    {
        var resolved = new List<RayContact>(contacts.Count);
        foreach (var contact in contacts)
        {
            if (contact.Hit.Face is not { } faceId)
                continue;
            if (FindSingularTrim(faceId, contact) is not { } trim)
            {
                resolved.Add(contact);
                continue;
            }
            var surface = GetFace(faceId).Surface;
            var a = EvaluateUv(trim.ParameterCurve, 0);
            var b = EvaluateUv(trim.ParameterCurve, 1);
            if (a.X > b.X || a.X == b.X && a.Y > b.Y)
                (a, b) = (b, a);
            resolved.Add(PoleContact(a));
            if (!isRay && a != b)
                resolved.Add(PoleContact(b));

            RayContact PoleContact(Point2d uv) =>
                new(new(BrepRayHitKind.Face, faceId.Index, surface.Evaluate(uv.X, uv.Y), contact.Hit.Distance), uv);
        }
        return resolved;
    }

    private BrepTrim? FindSingularTrim(BrepFaceId faceId, RayContact contact)
    {
        var face = GetFace(faceId);
        var uv = contact.Parameters;
        var domain = face.Surface.ActiveSurfaceBounds;
        var uvTolerance = RayEffectiveZero * Math.Max(Math.Max(domain.Width, domain.Height), double.Hypot(uv.X, uv.Y));
        var point = contact.Hit.Point;
        var pointTolerance = RayEffectiveZero * (1 + point.MaximumMagnitude);
        foreach (var loopId in face.Loops)
        {
            var loop = GetLoop(loopId);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.SingularVertex is { } vertex && GetVertex(vertex).Point.OffsetFrom(point).Length <= pointTolerance &&
                    trim.ParameterCurve.DropPoint(new(uv.X, uv.Y, 0), new(CurvePointQuery.Intersect, uvTolerance)).Solution.HasValue)
                    return trim;
            }
        }
        return null;
    }

    private RayContact? FindIncidentFace(RayContact contact, PreparedBrepRayQueries preparation)
    {
        for (var i = 0; i < _faces.Length; i++)
        {
            var face = _faces[i];
            for (var k = 0; k < face.Loops.Length; k++)
            {
                var loop = GetLoop(face.Loops[k]);
                for (var j = 0; j < loop.TrimCount; j++)
                {
                    var trim = loop.GetTrim(j);
                    if (GetBoundaryFraction(contact, trim) is not { } fraction)
                        continue;
                    var chart = face.Surface.ActiveSurfaceBounds;
                    var resolved = preparation.ReadTrim(new(i), k, j, trim);
                    var trimPoint = EvaluateUv(resolved.ParameterCurve, Math.Clamp(fraction, 0, 1));
                    var uv = new Point2d(chart.U.Clamp(trimPoint.X), chart.V.Clamp(trimPoint.Y));
                    return new(new(BrepRayHitKind.Face, i, face.Surface.Evaluate(uv.X, uv.Y), contact.Hit.Distance), uv);
                }
            }
        }
        return null;
    }

    private double? GetBoundaryFraction(RayContact contact, BrepTrim trim)
    {
        if (trim.Edge is not { } id)
            return contact.Hit.Vertex is { } singular && trim.SingularVertex == singular ? 0 : null;
        if (contact.Hit.Edge is { } contactedEdge && contactedEdge != id)
            return null;
        var edge = GetEdge(id);
        if (contact.Hit.Vertex is { } vertex)
            return edge.StartVertex == vertex ? 0 : edge.EndVertex == vertex ? 1 : null;
        return edge.Interval.Length > 0 ? (contact.EdgeParameter - edge.Interval.Min) / edge.Interval.Length : 0;
    }

    private static bool SameFaceLocation(BSplineSurface surface, RayContact hit, BrepRayFaceIntersection other, bool identifySeams)
    {
        var point = hit.Hit.Point;
        if (point.OffsetFrom(other.Point).Length > RayEffectiveZero * (1 + point.MaximumMagnitude))
            return false;
        var a = hit.Parameters;
        var b = other.SurfaceParameters;
        var bounds = surface.ActiveSurfaceBounds;
        return SameAxis(a.X, b.X, bounds.U, SurfaceParameterAxis.U) && SameAxis(a.Y, b.Y, bounds.V, SurfaceParameterAxis.V);

        bool SameAxis(double left, double right, ParameterInterval interval, SurfaceParameterAxis axis)
        {
            var epsilon = RayEffectiveZero * Math.Max(interval.Length, Math.Max(Math.Abs(interval.Min), Math.Abs(interval.Max)));
            if (Math.Abs(left - right) <= epsilon)
                return true;
            return identifySeams && Math.Abs(Math.Min(left, right) - interval.Min) <= epsilon &&
                Math.Abs(Math.Max(left, right) - interval.Max) <= epsilon && surface.IsClosed(axis);
        }
    }
}
