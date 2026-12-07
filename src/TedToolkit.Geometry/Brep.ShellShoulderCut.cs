// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/consumed.rs and clip.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryCutConsumedRibs(PlanarCellSupport[] supports, Point3d origin, double wall, double tolerance,
        double resolution, CancellationToken cancellationToken)
    {
        if (_edges.Any(static edge => edge.StartVertex is null || edge.EndVertex is null))
            return null;
        var sourceTolerance = Tolerance > 0 ? Tolerance : tolerance;
        var points = Array.ConvertAll(_vertices, vertex => vertex.Point.OffsetFrom(origin));
        var endpoints = Array.ConvertAll(_edges, edge => (Start: edge.StartVertex!.Value.Index, End: edge.EndVertex!.Value.Index));
        var neighbors = new (int A, int B)[_edges.Length];
        var edgeHulls = new Vector3d[_edges.Length][];
        var faceHulls = new Vector3d[_faces.Length][];
        var boundary = new BrepEdgeId[_faces.Length][];
        for (var i = 0; i < neighbors.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sides = GetRadialEdgeUses(new(i));
            if (sides.Length != 2 || sides[0].Face == sides[1].Face)
                return null;
            neighbors[i] = (sides[0].Face.Index, sides[1].Face.Index);
            var edge = _edges[i];
            edgeHulls[i] = IsAffineBooleanEdge(edge.Curve) ? [points[endpoints[i].Start], points[endpoints[i].End]]
                : ReadRibEdgeHull(edge, origin) ?? [];
            if (edgeHulls[i].Length == 0)
                return null;
        }
        for (var i = 0; i < boundary.Length; i++)
        {
            boundary[i] = GetFaceEdgeIds(new(i));
            if (supports[i].Normal == default)
            {
                var surface = _faces[i].Surface;
                if (ReadRibHull(surface.ControlPoints, surface.Weights, origin) is not { } hull)
                    return null;
                faceHulls[i] = hull;
            }
        }

        var candidates = new List<(HashSet<int> Faces, int Persistent, int Shoulder)>();
        for (var seed = 0; seed < supports.Length; seed++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = supports[seed];
            if (a.IsStationary || a.Normal == default)
                continue;
            for (var persistent = 0; persistent < supports.Length; persistent++)
            {
                var p = supports[persistent];
                if (persistent == seed || p.IsStationary || p.Normal == default || _faces[persistent].Loops.Length != 1 ||
                    a.Normal.Add(p.Normal).Length > RibAngularRoundoff)
                    continue;
                var gap = a.Level + p.Level;
                if (!(gap > sourceTolerance && gap <= 2 * wall + sourceTolerance + resolution) || !InSlab(seed, p, gap))
                    continue;

                var group = new HashSet<int> { seed };
                var pending = new Queue<int>();
                pending.Enqueue(seed);
                while (pending.TryDequeue(out var face))
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    foreach (var edge in boundary[face])
                    {
                        var other = OtherSide(edge, face);
                        if (other != persistent && !supports[other].IsStationary && !group.Contains(other) &&
                            InSlab(other, p, gap))
                        {
                            group.Add(other);
                            pending.Enqueue(other);
                        }
                    }
                }
                if (!group.Any(face => boundary[face].Any(edge => OtherSide(edge, face) == persistent)))
                    continue;
                foreach (var edge in boundary[seed])
                {
                    var shoulder = OtherSide(edge, seed);
                    if (shoulder == persistent || group.Contains(shoulder) || supports[shoulder].IsStationary ||
                        supports[shoulder].Normal == default || !IsAffineBooleanEdge(_edges[edge.Index].Curve) ||
                        GetEdgeConvexityAtVertex(edge, new(endpoints[edge.Index].Start), RibAngularRoundoff) is not false)
                        continue;
                    var shoulderPlane = supports[shoulder];
                    var opposite = new PlanarCellSupport(shoulderPlane.Normal.Scale(-1), -shoulderPlane.Level, false);
                    if (group.Any(face => !InSlab(face, opposite, double.PositiveInfinity)) ||
                        group.Any(face => face != seed && supports[face].Normal != default && Perpendicular(supports[face], a) &&
                            Perpendicular(supports[face], shoulderPlane)))
                        continue;
                    candidates.Add((group, persistent, shoulder));
                    break;
                }
            }
        }

        foreach (var heading in candidates.Select(candidate => candidate.Shoulder).Distinct())
        {
            cancellationToken.ThrowIfCancellationRequested();
            var shoulder = supports[heading];
            var group = candidates.Where(candidate => shoulder.IsCoincidentWith(supports[candidate.Shoulder], resolution)).ToArray();
            var consumed = group.SelectMany(candidate => candidate.Faces).ToHashSet();
            var persistentFaces = group.Select(candidate => candidate.Persistent).Distinct().Where(face => !consumed.Contains(face));
            if (Enumerable.Range(0, supports.Length).Any(face => !consumed.Contains(face) &&
                (supports[face].Normal == default || !Perpendicular(supports[face], shoulder) && !OnOrBelow(face, shoulder))) ||
                consumed.Any(face => boundary[face].Any(edge => supports[OtherSide(edge, face)].IsStationary)))
                continue;

            var topVertices = consumed.SelectMany(face => boundary[face])
                .SelectMany(edge => new[] { endpoints[edge.Index].Start, endpoints[edge.Index].End }).ToHashSet();
            var clear = true;
            for (var i = 0; i < neighbors.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var (a, b) = neighbors[i];
                if (consumed.Contains(a) || consumed.Contains(b))
                    continue;
                if (edgeHulls[i].All(point => Project(point, shoulder).High <= sourceTolerance))
                    continue;
                var (start, end) = endpoints[i];
                var first = Project(points[start], shoulder);
                var second = Project(points[end], shoulder);
                var (below, above, top) = first.High <= second.High ? (first, second, end) : (second, first, start);
                var direction = points[end].Subtract(points[start]);
                if (!(IsAffineBooleanEdge(_edges[i].Curve) && below.High <= sourceTolerance && above.Low > sourceTolerance &&
                      topVertices.Contains(top) &&
                      Perpendicular(supports[a], shoulder) && Perpendicular(supports[b], shoulder) &&
                      direction.Cross(shoulder.Normal).Length <= RibAngularRoundoff * direction.Length))
                {
                    clear = false;
                    break;
                }
            }
            if (!clear)
                continue;
            var hullPoints = edgeHulls.SelectMany(static hull => hull)
                .Concat(faceHulls.Where(static hull => hull is not null).SelectMany(static hull => hull));
            if (CutAtShoulder(heading, shoulder, origin, hullPoints, tolerance, resolution, cancellationToken) is not { } clipped ||
                clipped._faces.Length >= _faces.Length)
                continue;
            var reduced = clipped.ReadPlanarFaceSupports(new bool[clipped._faces.Length], origin, resolution, cancellationToken);
            if (persistentFaces.All(face => MatchRibSupport(reduced, supports[face], resolution) is var found && found >= 0 &&
                RibBoundaryStaysOn(new(face), clipped, new(found), tolerance, cancellationToken)))
                return clipped;
        }
        return null;

        int OtherSide(BrepEdgeId edge, int face)
        {
            var (a, b) = neighbors[edge.Index];
            return a == face ? b : a;
        }

        bool InSlab(int face, PlanarCellSupport plane, double gap) => OverFace(face, point =>
        {
            var (low, high) = Project(point, plane);
            return low >= -gap - sourceTolerance && high <= sourceTolerance;
        });

        bool OnOrBelow(int face, PlanarCellSupport plane) => OverFace(face, point => Project(point, plane).High <= sourceTolerance);

        // A planar face reaches its extrema on its spatial trims. The modeled
        // rectangle of a curved face supplies a positive rational surface hull.
        bool OverFace(int face, Func<Vector3d, bool> predicate) => faceHulls[face] is { } hull
            ? hull.All(predicate)
            : boundary[face].Length > 0 && boundary[face].All(edge => edgeHulls[edge.Index].All(predicate));

        (double Low, double High) Project(Vector3d q, PlanarCellSupport plane)
        {
            var n = plane.Normal;
            var at = n.Dot(q) - plane.Level;
            var magnitude = Math.Abs(n.X * q.X) + Math.Abs(n.Y * q.Y) + Math.Abs(n.Z * q.Z) + Math.Abs(plane.Level);
            var padding = magnitude * (RibAngularRoundoff / 2) + resolution;
            return (at - padding, at + padding);
        }

        static bool Perpendicular(PlanarCellSupport a, PlanarCellSupport b) =>
            Math.Abs(a.Normal.Dot(b.Normal)) <= RibAngularRoundoff;
    }

    private Brep? CutAtShoulder(int face, PlanarCellSupport shoulder, Point3d origin, IEnumerable<Vector3d> hullPoints,
        double tolerance, double resolution, CancellationToken cancellationToken)
    {
        var guide = GetFaceEdgeIds(new(face)).Select(GetEdge).FirstOrDefault(edge => IsAffineBooleanEdge(edge.Curve));
        if (guide.Curve is null)
            return null;
        var axis = GetVertex(guide.EndVertex!.Value).Point.OffsetFrom(GetVertex(guide.StartVertex!.Value).Point);
        if (!Frame3d.TryCreateFromStep(origin.Along(shoulder.Normal, shoulder.Level), shoulder.Normal, axis, out var frame))
            return null;
        var bounds = Bounds3d.Empty;
        var worldPoints = hullPoints.Select(point => origin.Along(point, 1));
        foreach (var point in worldPoints)
        {
            cancellationToken.ThrowIfCancellationRequested();
            bounds = bounds.Include(frame.ToLocal(point));
        }
        var pad = Math.Max(bounds.Size.Length, tolerance);
        var size = bounds.Size;
        if (!(pad > 0 && double.IsFinite(pad) && bounds.Max.Z > resolution))
            return null;
        var lowerCorner = frame.ToWorld(new Vector3d(bounds.Min.X - pad, bounds.Min.Y - pad, 0));
        var cutter = BrepPrimitives.CreateBox(frame.Translate(lowerCorner),
            size.X + 2 * pad, size.Y + 2 * pad, bounds.Max.Z + pad).WithTolerance(tolerance);
        try
        {
            var cut = BooleanCore(this, cutter, BrepBooleanOperation.Difference, tolerance, cancellationToken);
            return cut.IsManifoldSolid ? cut : null;
        }
        catch (NotSupportedException)
        {
            // A cut through a shoulder vertex can have several spatial sector candidates.
            // On a certified extrusion the same cut is a single planar half-space operation.
            return CutPrismaticShoulder(shoulder, frame.Origin, worldPoints, tolerance, cancellationToken);
        }
    }

    private Brep? CutPrismaticShoulder(PlanarCellSupport shoulder, Point3d origin, IEnumerable<Point3d> hullPoints, double tolerance,
        CancellationToken cancellationToken)
    {
        if (!CanReadPrismTopology() || GetEdgeVertexBoxSize() is not { } size)
            return null;
        foreach (var face in _faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryGetPrismPlane(face, out var plane, out _) ||
                Math.Abs(plane.ZAxis.Dot(shoulder.Normal)) > RibAngularRoundoff ||
                !Frame3d.TryCreateFromStep(origin, plane.ZAxis, shoulder.Normal, out var frame) ||
                ReadPrismGeometry(frame, size, size * 1e-10, cancellationToken) is not { } prism)
                continue;

            var bounds = Bounds3d.Empty;
            foreach (var point in hullPoints)
                bounds = bounds.Include(frame.ToLocal(point));
            var low = bounds.Min.X - size;
            var bottom = bounds.Min.Y - size;
            var top = bounds.Max.Y + size;
            var rectangle = new PlanarProfileLoop(
                [new ProfileLine(new(low, bottom), new(0, bottom)), new ProfileLine(new(0, bottom), new(0, top)),
                 new ProfileLine(new(0, top), new(low, top)), new ProfileLine(new(low, top), new(low, bottom))]);
            var zone = Math.Clamp(tolerance / 16, 1e-9, 1);
            var cut = PlanarProfileBoolean.Combine([prism.Region], [new(rectangle, [])],
                PlanarBooleanOperation.Intersection, zone, cancellationToken);
            if (cut.Length == 1)
                return BrepPrimitives.CreateProfilePrism(cut[0], frame, prism.Lower, prism.Upper, zone, tolerance);
        }
        return null;
    }
}
