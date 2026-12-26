// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts SmBrep::RayFire and SmBrep::LocalCurveSector in USD BRep v1.0.2.
// Adapts topology/brep/p2.rs::ray_fire_with_bbox_and_solver and error/topology.rs::HitAtRayStart.

namespace TedToolkit.Geometry;

/// <summary>The kind of B-rep entity found by a ray.</summary>
public enum BrepRayHitKind
{
    /// <summary>A point on a trimmed face.</summary>
    Face,
    /// <summary>A point on a topological edge, including wire edges and seams.</summary>
    Edge,
    /// <summary>A topological vertex.</summary>
    Vertex,
}

/// <summary>The first topological contact of a ray with a B-rep.</summary>
public readonly struct BrepRayHit
{
    private readonly int _index;

    internal BrepRayHit(BrepRayHitKind kind, int index, Point3d point, double distance)
    {
        Kind = kind;
        _index = index;
        Point = point;
        Distance = distance;
    }

    /// <summary>Gets the kind of entity identified by the hit.</summary>
    public BrepRayHitKind Kind { get; }
    /// <summary>Gets the hit position on the entity.</summary>
    public Point3d Point { get; }
    /// <summary>Gets the longitudinal distance from the origin in model units.</summary>
    public double Distance { get; }
    /// <summary>Gets the entity ID for a face hit.</summary>
    public BrepFaceId? Face => Kind == BrepRayHitKind.Face ? new(_index) : null;
    /// <summary>Gets the entity ID for an edge hit.</summary>
    public BrepEdgeId? Edge => Kind == BrepRayHitKind.Edge ? new(_index) : null;
    /// <summary>Gets the entity ID for a vertex hit.</summary>
    public BrepVertexId? Vertex => Kind == BrepRayHitKind.Vertex ? new(_index) : null;
}

/// <summary>The measurements of a selected contact too close to the ray origin to resolve its side.</summary>
/// <param name="Distance">The signed distance of the selected contact from the original ray origin.</param>
/// <param name="Tolerance">The strict distance threshold scaled by the origin's largest coordinate magnitude.</param>
public readonly record struct BrepRayStartHit(double Distance, double Tolerance);

/// <summary>The first contact and the region inferred from the ray segment up to that contact.</summary>
/// <param name="Hit">The first contact, or null when the ray misses or starts on the boundary.</param>
/// <param name="Region">The region ID in the queried B-rep. A body miss returns the exterior region and a shell miss returns null.
/// The value is null when no region exists, the origin is on the boundary, or the local sector is indeterminate.</param>
/// <param name="StartsOnBoundary">Whether the ray contacts the boundary at the origin to numerical precision.</param>
public readonly record struct BrepRayResult(BrepRayHit? Hit, BrepRegionId? Region, bool StartsOnBoundary)
{
    /// <summary>Gets the distance and strict threshold for a start hit reported by the query, or null otherwise.</summary>
    public BrepRayStartHit? HitAtStart { get; internal init; }
}

public sealed partial class Brep
{
    private const double RayEffectiveZero = 1e-12;
    private const double RayAngularZero = Math.PI / 1_800_000;
    private const double RayDefaultTolerance = 1e-5;

    /// <summary>Fires a ray at the B-rep and classifies the region on the origin side of its first contact.</summary>
    /// <param name="origin">The finite start of the ray.</param>
    /// <param name="direction">A finite nonzero direction. The query normalizes it before measuring distance.</param>
    /// <param name="tolerance">The nonnegative finite distance allowed for a geometric contact.</param>
    /// <param name="maximumDistance">The optional finite limit in model units.</param>
    /// <returns>The first contact, including its topological ID, and the region where the ray starts.</returns>
    /// <remarks>Vertex and edge contacts take precedence over nearby higher-dimensional contacts.
    /// A search with no contact within its limit reports the exterior region, including a ray that ends before leaving a bounded region.</remarks>
    /// <exception cref="ArgumentException">The origin or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or distance limit is invalid.</exception>
    /// <exception cref="ArithmeticException">Required trim geometry cannot be recovered or the contact search exceeds the available precision.</exception>
    public BrepRayResult RayFire(Point3d origin, Vector3d direction, double tolerance = RayDefaultTolerance,
        double? maximumDistance = null)
    {
        if (!origin.IsFinite)
            throw new ArgumentException("A finite origin is required.", nameof(origin));
        if (!direction.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (maximumDistance.HasValue && !(maximumDistance.Value >= 0 && double.IsFinite(maximumDistance.Value)))
            throw new ArgumentOutOfRangeException(nameof(maximumDistance));

        return FireRay(new(origin, unit), tolerance, maximumDistance, PrepareRaySearch(tolerance));
    }

    private BrepRayResult FireRay(Line3d ray, double tolerance, double? maximumDistance, RaySearchGeometry geometry)
    {
        var exterior = GetRayExteriorRegion();
        var (bounds, splines, preparation) = geometry;
        var zero = RayEffectiveZero * (1 + ray.Origin.MaximumMagnitude);
        var end = GetRaySearchLimit(ray, bounds, tolerance + zero, maximumDistance);
        if (end is not { } distance)
            return new(null, exterior, false);

        var contacts = new List<RayContact>();
        CollectRayVertices(ray, distance, tolerance, contacts);
        CollectRayEdges(ray, distance, tolerance, splines, contacts);
        CollectRayFaces(ray, distance, tolerance, tolerance, contacts, preparation);
        if (contacts.Count == 0)
            return new(null, exterior, false);

        var radius = bounds.Max.OffsetFrom(bounds.Midpoint).Length;
        return ResolveRayContact(ray, contacts, 1e-6 * 100 * (1 + radius), preparation);
    }

    private BrepRayResult ResolveRayContact(Line3d ray, List<RayContact> contacts, double stationTolerance,
        PreparedBrepRayQueries preparation)
    {
        // The native tie band follows the minimum, but the start check is made on
        // the selected contact, which can be a slightly later edge or vertex.
        var first = contacts[0];
        var minimum = first.Station;
        for (var i = 1; i < contacts.Count; i++)
        {
            var candidate = contacts[i];
            var station = candidate.Station;
            if (station < minimum - stationTolerance)
            {
                first = candidate;
                minimum = station;
            }
            else if (station - minimum < stationTolerance)
            {
                minimum = Math.Min(minimum, station);
                if ((int)candidate.Hit.Kind > (int)first.Hit.Kind ||
                    candidate.Hit.Kind == first.Hit.Kind && station < first.Station)
                    first = candidate;
            }
        }
        if (ReadRayStartHit(ray.Origin, first.Station) is { } refusal)
            return new(null, null, true) { HitAtStart = refusal };

        var towardOrigin = ray.Direction.Scale(-1);
        var probe = ray.Evaluate(first.Hit.Distance).Along(towardOrigin, 10 * RayDefaultTolerance);
        return new(first.Hit, FindRayRegion(first, towardOrigin, probe, preparation), false);
    }

    private static BrepRayStartHit? ReadRayStartHit(Point3d origin, double distance)
    {
        var threshold = RayEffectiveZero * (1 + origin.MaximumMagnitude);
        return distance < threshold ? new(distance, threshold) : null;
    }

    private sealed record RaySearchGeometry(Bounds3d Bounds, BSplineCurve[] EdgeSplines, PreparedBrepRayQueries Preparation);

    private RaySearchGeometry PrepareRaySearch(double tolerance, PreparedBrepRayQueries? preparation = null)
    {
        var bounds = Bounds3d.Empty;
        var splines = new BSplineCurve[_edges.Length];
        for (var i = 0; i < splines.Length; i++)
        {
            splines[i] = BrepCurveGeometry.ToBoundedSpline(_edges[i], Math.Max(tolerance / 4, RayEffectiveZero));
            foreach (var point in splines[i].ControlPoints)
                bounds = bounds.Include(point);
        }
        foreach (var vertex in _vertices)
            bounds = bounds.Include(vertex.Point);
        return new(IncludeRayFaceBounds(bounds), splines, preparation ?? PrepareRayQueries());
    }

    private Bounds3d IncludeRayFaceBounds(Bounds3d bounds)
    {
        foreach (var face in _faces)
            foreach (var point in face.Surface.ControlPoints)
                bounds = bounds.Include(point);
        return bounds;
    }

    private static double? GetRaySearchLimit(Line3d ray, Bounds3d bounds, double padding, double? maximumDistance = null)
    {
        if (!bounds.IsValid)
            return null;
        var unit = ray.Direction;
        var corner = new Point3d(unit.X >= 0 ? bounds.Max.X : bounds.Min.X,
            unit.Y >= 0 ? bounds.Max.Y : bounds.Min.Y, unit.Z >= 0 ? bounds.Max.Z : bounds.Min.Z);
        var end = Math.Min(maximumDistance ?? double.MaxValue, corner.OffsetFrom(ray.Origin).Dot(unit) + padding);
        if (!double.IsFinite(end))
            throw new ArithmeticException("The projected B-rep bounds exceed the finite parameter range.");
        return end >= 0 ? end : null;
    }

    private BrepRegionId? GetRayExteriorRegion()
    {
        for (var i = 0; i < _regions.Length; i++)
            if (_regions[i].IsExterior)
                return new(i);
        return _regions.Length == 0 ? null : new BrepRegionId(0);
    }

    private void CollectRayVertices(Line3d ray, double end, double tolerance, List<RayContact> contacts)
    {
        for (var i = 0; i < _vertices.Length; i++)
        {
            var point = _vertices[i].Point;
            var projection = ray.ClosestPointTo(point);
            if (projection.Parameter >= 0 && projection.Parameter <= end && projection.Distance <= tolerance)
                contacts.Add(new(new(BrepRayHitKind.Vertex, i, point, projection.Parameter)));
        }
    }

    private void CollectRayEdges(Line3d ray, double end, double tolerance, BSplineCurve[] splines, List<RayContact> contacts)
    {
        var options = new SpatialDirectedPointSearchOptions(SpatialDirectedPointQuery.Ray, tolerance, MaximumDistance: end);
        for (var i = 0; i < _edges.Length; i++)
            CollectRayEdge(new(i), ray, end, splines[i], options, contacts);
    }

    private void CollectRayEdge(BrepEdgeId id, Line3d ray, double end, BSplineCurve spline,
        SpatialDirectedPointSearchOptions options, List<RayContact> contacts)
    {
        var edge = GetEdge(id);
        foreach (var hit in spline.SolveTopologyRay(ray.Origin, ray.Direction, options, edge.RayTraversalIsReversed))
        {
            var parameter = hit.Parameters.Min;
            var point = hit.Point;
            var side = hit.Side;
            if (edge.Curve is not BSplineCurve)
            {
                var projected = edge.Curve.DropPoint(point, interval: edge.Interval).Solution;
                if (projected is not { } original)
                    continue;
                parameter = original.Parameters.Min;
                point = original.Point;
                side = parameter == edge.Interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
            }
            var projection = ray.ClosestPointTo(point);
            if (projection.Parameter >= 0 && projection.Parameter <= end && projection.Distance <= options.DistanceTolerance)
                contacts.Add(new(new(BrepRayHitKind.Edge, id.Index, point, projection.Parameter), EdgeParameter: parameter, EdgeSide: side));
        }
    }

    private void CollectRayFaces(Line3d ray, double end, double tolerance, double trimTolerance, List<RayContact> contacts,
        PreparedBrepRayQueries preparation, int[]? targetFaces = null)
    {
        var range = new ParameterInterval(0, end);
        var zero = RayEffectiveZero * (1 + ray.Origin.MaximumMagnitude);
        for (var candidate = 0; candidate < (targetFaces?.Length ?? _faces.Length); candidate++)
        {
            var i = targetFaces is null ? candidate : targetFaces[candidate];
            var face = _faces[i];
            var candidates = face.Surface.IntersectCurve(ray, tolerance, range, face.Surface.ActiveSurfaceBounds);
            if (candidates.Points.IsEmpty && candidates.Overlaps.IsEmpty)
                continue;
            var region = preparation.ReadRegion(new(i));
            var intersections = ClipFaceIntersections(candidates, region, trimTolerance);
            foreach (var hit in intersections.Points)
            {
                // A tolerant foot on the starting plane still needs to lie forward on the supporting ray.
                var station = ray.ClosestParameterTo(hit.SurfacePoint);
                if (station >= -zero && station <= end + zero)
                    contacts.Add(new(new(BrepRayHitKind.Face, i, hit.SurfacePoint, range.Clamp(station)), hit.SurfaceParameters,
                        hit.SurfaceUSide, hit.SurfaceVSide, SignedStation: station));
            }
            foreach (var overlap in intersections.Overlaps)
            {
                var trace = overlap.Trace;
                var t = trace.DomainStart;
                var raw = trace.EvaluateUv(t);
                var uv = new Point2d(Math.Clamp(raw.X, trace.SurfaceDomain.Min.X, trace.SurfaceDomain.Max.X),
                    Math.Clamp(raw.Y, trace.SurfaceDomain.Min.Y, trace.SurfaceDomain.Max.Y));
                if (region.IsInterior(uv))
                    contacts.Add(new(new(BrepRayHitKind.Face, i, trace.Evaluate(t), t), uv));
            }
        }
    }

    private BrepRegionId? FindRayRegion(RayContact contact, Vector3d towardOrigin, Point3d probe, PreparedBrepRayQueries preparation)
    {
        if (contact.Hit.Vertex is { } vertex)
            return FindRayVertexRegion(vertex, towardOrigin, probe, preparation);
        if (contact.Hit.Edge is { } edge)
            return FindRayEdgeRegion(edge, contact.EdgeParameter, contact.EdgeSide, towardOrigin, preparation);
        var face = contact.Hit.Face!.Value;
        var surface = GetFace(face).Surface;
        if (surface.TryEvaluateNormal(contact.Parameters.X, contact.Parameters.Y, out var normal, contact.USide, contact.VSide))
        {
            var signedSide = normal.Dot(towardOrigin);
            if (Math.Abs(signedSide) > RayAngularZero)
                return FindRayFaceRegion(face, signedSide);
        }
        return FindRayFaceRegionByDrop(face, probe, preparation, contact.Parameters);
    }

    private BrepRegionId? FindRayFaceRegionByDrop(BrepFaceId id, Point3d probe, PreparedBrepRayQueries preparation,
        Point2d? preferredParameters = null)
    {
        var face = GetFace(id);
        var surface = face.Surface;
        var range = preparation.ReadRegion(id).Domain;
        if (!surface.TryDropPoint(probe, out var drop, range, preferredParameters: preferredParameters) ||
            drop.Distance < RayEffectiveZero ||
            !surface.TryEvaluateNormal(drop.Parameters.X, drop.Parameters.Y, out var normal))
            return null;
        return FindRayFaceRegion(id, normal.Dot(probe.OffsetFrom(drop.Point)));
    }

    private BrepRegionId? FindRayFaceRegion(BrepFaceId face, double signedSide)
    {
        var use = new BrepFaceUse(face, signedSide <= 0);
        foreach (var shell in _shells)
            if (shell.Faces.Contains(use))
                return shell.Region;
        return null;
    }

    private BrepRegionId? FindRayEdgeRegion(BrepEdgeId id, double parameter, SplineKnotSide knotSide, Vector3d towardOrigin,
        PreparedBrepRayQueries preparation)
    {
        foreach (var shell in _shells)
            if (shell.WireEdges.Contains(id))
                return shell.Region;

        var edge = GetEdge(id);
        var jet = edge.Curve.EvaluateJet(parameter, knotSide);
        if (!jet.FirstDerivative.TryNormalizeDirection(out var tangent) || tangent.Cross(towardOrigin).Length < RayEffectiveZero)
            return null;
        var fraction = edge.Interval.Length == 0 ? 0 : (parameter - edge.Interval.Min) / edge.Interval.Length;
        BrepRegionId? region = null;
        var bestAngle = double.PositiveInfinity;
        var bestOnFirstSide = false;

        // Each use contributes the sector starting at its inward binormal and turning toward its owning side.
        foreach (var shell in _shells)
            foreach (var faceUse in shell.Faces)
            {
                var face = GetFace(faceUse.Face);
                for (var i = 0; i < face.Loops.Length; i++)
                {
                    var loop = GetLoop(face.Loops[i]);
                    for (var j = 0; j < loop.TrimCount; j++)
                    {
                        var trim = loop.GetTrim(j);
                        if (trim.Edge != id)
                            continue;
                        var resolved = preparation.ReadTrim(faceUse.Face, i, j, trim);
                        var use = new BrepEdgeUse(id, resolved.IsReversed, resolved.ParameterCurve);
                        if (!TryGetRadialFrame(faceUse, use, fraction, tangent, out var normal, out var inward))
                            continue;
                        var angle = Math.Atan2(normal.Dot(towardOrigin), inward.Dot(towardOrigin));
                        if (Math.Abs(angle) <= RayEffectiveZero)
                            angle = 0;
                        else if (angle < 0)
                            angle += Math.Tau;
                        var onFirstSide = faceUse.IsReversed == face.FirstSideIsReversed;
                        if (angle < bestAngle || angle == bestAngle && onFirstSide && !bestOnFirstSide)
                        {
                            bestAngle = angle;
                            bestOnFirstSide = onFirstSide;
                            region = shell.Region;
                        }
                    }
                }
            }
        return region;
    }

    internal bool TryGetRadialFrame(BrepFaceUse side, BrepEdgeUse trim, double fraction, Vector3d intrinsicTangent,
        out Vector3d normal, out Vector3d inward)
    {
        inward = default;
        var surface = GetFace(side.Face).Surface;
        var uv = EvaluateUv(trim.ParameterCurve, Math.Clamp(fraction, 0, 1));
        var u = Math.Clamp(uv.X, surface.DomainU.Start, surface.DomainU.End);
        var v = Math.Clamp(uv.Y, surface.DomainV.Start, surface.DomainV.End);
        if (!surface.TryEvaluateNormal(u, v, out normal))
            return false;
        var alongUse = trim.IsReversed != side.IsReversed ? intrinsicTangent.Scale(-1) : intrinsicTangent;
        if (side.IsReversed)
            normal = normal.Scale(-1);
        return normal.Cross(alongUse).TryNormalizeDirection(out inward);
    }

    private BrepRegionId? FindRayVertexRegion(BrepVertexId vertex, Vector3d towardOrigin, Point3d probe,
        PreparedBrepRayQueries preparation)
    {
        var votes = new Dictionary<BrepRegionId, int>();
        var sectors = new Dictionary<(BrepEdgeId Edge, bool AtEnd), BrepRegionId?>();
        foreach (var shell in _shells)
            foreach (var wire in shell.WireEdges)
            {
                var edge = GetEdge(wire);
                if (edge.StartVertex == vertex || edge.EndVertex == vertex)
                    Vote(shell.Region);
            }
        var sides = _shells.SelectMany(shell => shell.Faces.ToArray())
            .OrderBy(side => side.Face.Index).ThenBy(side => side.IsReversed != GetFace(side.Face).FirstSideIsReversed);
        foreach (var side in sides)
        {
            var face = GetFace(side.Face);
            foreach (var id in face.Loops)
                for (var i = 0; i < GetLoop(id).TrimCount; i++)
            {
                    var trim = GetLoopTrim(side, id, i);
                    if (trim.SingularVertex == vertex)
                        Vote(FindRayFaceRegionByDrop(side.Face, probe, preparation));
                    if (trim.Edge is not { } edgeId)
                        continue;
                    var edge = GetEdge(edgeId);
                    if ((trim.IsReversed ? edge.EndVertex : edge.StartVertex) != vertex)
                        continue;
                    var key = (edgeId, trim.IsReversed);
                    if (!sectors.TryGetValue(key, out var sector))
                    {
                        sector = trim.IsReversed
                            ? FindRayEdgeRegion(edgeId, edge.Interval.Max, SplineKnotSide.Left, towardOrigin, preparation)
                            : FindRayEdgeRegion(edgeId, edge.Interval.Min, SplineKnotSide.Right, towardOrigin, preparation);
                        sectors.Add(key, sector);
                    }
                    Vote(sector);
                }
        }
        return votes.Count == 0 ? null : votes.MaxBy(vote => vote.Value).Key;

        void Vote(BrepRegionId? region)
        {
            if (region is { } id)
                votes[id] = votes.GetValueOrDefault(id) + 1;
        }
    }

    private readonly record struct RayContact(BrepRayHit Hit, Point2d Parameters = default,
        SplineKnotSide USide = SplineKnotSide.Right, SplineKnotSide VSide = SplineKnotSide.Right,
        double EdgeParameter = 0, SplineKnotSide EdgeSide = SplineKnotSide.Right, double? SignedStation = null)
    {
        internal double Station => SignedStation ?? Hit.Distance;
    }
}
