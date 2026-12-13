// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the extended, merged planar shell in offset/offset_executive/{merge,p2}.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellDrainPocket(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if ((_faces.Length, _edges.Length, _vertices.Length, _loops.Length) != (14, 28, 17, 15) ||
            GetFace(opening) is not { Plane: not null, Loops.Length: 2 } top ||
            _faces.Any(face => face is not { Plane.DefiningPoints: null, SurfaceLabel: null, MassAttribute: null,
                Tolerance: 0, ProceduralBlend: null, ProceduralSweep: null, ScrewSweepDefinition: null,
                DraftedSurface: null, NativeScrewProvenance: null }) ||
            _edges.Any(edge => edge.MassAttribute is not null || edge.CurveLabel is not null ||
                !(edge.Interval.Length > 0 && double.IsFinite(edge.Interval.Length)) || edge.IsNativeBareLine is false ||
                edge.RayTraversalIsReversed) ||
            _vertices.Any(vertex => vertex.MassAttribute is not null))
            return null;

        try
        {
            var (origin, resolution) = ReadPlanarCellFrame(wall, tolerance);
            if (_vertices.Any(vertex => !UsesNominalZone(vertex.Tolerance)) || _edges.Any(edge => !UsesNominalZone(edge.Tolerance)) ||
                ReadRim(top.Loops[0]) is not { } outer || ReadRim(top.Loops[1]) is not { } inner ||
                outer.Walls.Intersect(inner.Walls).Any() || outer.Corners.Intersect(inner.Corners).Any() ||
                !CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid ||
                !CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;

            var stationary = new bool[_faces.Length];
            stationary[opening.Index] = true;
            var supports = ReadPlanarFaceSupports(stationary, origin, resolution, cancellationToken, allowHoles: true);
            for (var i = 0; i < supports.Length; i++)
                if (Math.Abs(supports[i].Level - supports[i].Normal.Dot(_faces[i].Plane!.Origin.OffsetFrom(origin))) > resolution)
                    return null;

            var up = supports[opening.Index].Normal;
            var used = outer.Walls.Concat(inner.Walls).Append(opening).ToHashSet();
            var bases = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i)).Where(id => !used.Contains(id)).ToArray();
            const double angleRoom = 1.0 / (1L << 40);
            if (bases.Length != 5 || bases.Where(id => PerpendicularToTop(id)).Any() ||
                bases.Where(id => supports[id.Index].Normal.Add(up).Length <= angleRoom).ToArray() is not [var floor] ||
                !IsRectangle(outer.Walls) || !IsRectangle(inner.Walls) ||
                inner.Walls.Any(side => !outer.Walls.Any(other => supports[side.Index].Normal.Cross(supports[other.Index].Normal).Length <= angleRoom)))
                return null;

            var slopes = bases.Where(id => id != floor).ToArray();
            if (slopes.Any(id => GetFace(id).Loops.Length != 1 ||
                !(supports[id.Index].Normal.Dot(up) > angleRoom && supports[id.Index].Normal.Cross(up).Length > angleRoom)))
                return null;
            var floorCorners = Array.ConvertAll(slopes, id => DrainLoopVertices(GetFace(id).Loops[0]));
            if (floorCorners.Any(corners => corners.Length != 3 || corners.Distinct().Count() != 3) ||
                floorCorners.Aggregate((a, b) => a.Intersect(b).ToArray()) is not [var drain])
                return null;
            var floorRim = floorCorners.SelectMany(corners => corners).Distinct().Where(id => id != drain).ToArray();
            if (floorRim.Length != 4 || !IsDroppingFloor(floorRim, drain, inner.Corners))
                return null;

            BrepFaceId[] slabFaces = [opening, .. outer.Walls, floor];
            BrepFaceId[] pocketFaces = [opening, .. inner.Walls, .. slopes];
            var slabSupports = Array.ConvertAll(slabFaces, face => supports[face.Index]);
            var pocketSupports = Array.ConvertAll(pocketFaces,
                face => face == opening ? supports[face.Index] : ReverseDrainSupport(supports[face.Index]));
            var slab = MakeCell(slabSupports, 0);
            var pocket = MakeCell(pocketSupports, 0);
            if (!MatchesSource(slab, slabFaces, outer.Corners, (6, 12, 8)) || !MatchesSource(pocket, pocketFaces, inner.Corners, (9, 16, 9)))
                return null;

            var inset = MakeCell(slabSupports, -wall);
            var grown = MakeCell(pocketSupports, wall);
            // The pocket lining lies entirely inside the hollowed slab below the common top.
            // Prove clearance against each moved support before composing the separated walls.
            if (grown.Vertices.ToArray().Any(vertex => slabSupports.Skip(1).Any(support =>
                    support.Level - wall - support.Normal.Dot(vertex.Point.OffsetFrom(origin)) <= 2 * tolerance)) ||
                (grown._faces.Length, grown._edges.Length, grown._vertices.Length) != (9, 21, 14))
                return null;

            var outerWall = Boolean(slab, inset, BrepBooleanOperation.Difference, tolerance, cancellationToken);
            var lining = Boolean(grown, pocket, BrepBooleanOperation.Difference, tolerance, cancellationToken);
            if ((outerWall._faces.Length, outerWall._edges.Length, outerWall._vertices.Length) != (11, 24, 16) ||
                (lining._faces.Length, lining._edges.Length, lining._vertices.Length) != (17, 37, 23))
                return null;
            var result = BrepStitcher.Compose([outerWall, lining], preserveRadialOrder: true);
            if (result.GetMaterialCensus() != (2, 0) || !result.CheckBrep(BrepValidationLevel.Full,
                    cancellationToken: cancellationToken).IsValid ||
                !result.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward)
                return null;
            if (lineage is not null && !TryReadDrainPocketLineage(outerWall, lining, result, slabFaces, pocketFaces,
                    supports, origin, wall, resolution, cancellationToken, lineage))
                return null;
            return result;

            bool UsesNominalZone(double zone) => zone == 0 || Math.Abs(zone - Tolerance) <= resolution;

            bool PerpendicularToTop(BrepFaceId face) => Math.Abs(supports[face.Index].Normal.Dot(up)) <= angleRoom;

            bool IsRectangle(BrepFaceId[] walls)
            {
                for (var i = 0; i < walls.Length; i++)
                {
                    var id = walls[i];
                    var axis = supports[id.Index].Normal;
                    var next = supports[walls[(i + 1) % 4].Index].Normal;
                    var opposite = supports[walls[(i + 2) % 4].Index].Normal;
                    var face = GetFace(id);
                    if (face.Loops.Length != 1 || GetLoop(face.Loops[0]).Edges.Length != 4 || !PerpendicularToTop(id) ||
                        Math.Abs(axis.Dot(next)) > angleRoom || axis.Add(opposite).Length > angleRoom)
                        return false;
                }
                return true;
            }

            bool IsDroppingFloor(BrepVertexId[] rim, BrepVertexId tip, BrepVertexId[] openingCorners)
            {
                var points = Array.ConvertAll(rim, id => GetVertex(id).Point);
                var topPoints = Array.ConvertAll(openingCorners, id => GetVertex(id).Point);
                var floorLevel = up.Dot(points[0].OffsetFrom(origin));
                var depth = supports[opening.Index].Level - floorLevel;
                return depth > wall + 2 * tolerance && floorLevel - up.Dot(GetVertex(tip).Point.OffsetFrom(origin)) > resolution &&
                    points.All(point => Math.Abs(up.Dot(point.OffsetFrom(origin)) - floorLevel) <= resolution &&
                        topPoints.Count(corner => corner.OffsetFrom(point.Along(up, depth)).Length <= resolution) == 1);
            }

            Brep MakeCell(PlanarCellSupport[] planes, double distance) =>
                BrepPrimitives.BuildPlanarCell(planes, origin, distance, tolerance, resolution, cancellationToken);

            bool MatchesSource(Brep cell, BrepFaceId[] reference, BrepVertexId[] cap, (int, int, int) topology)
            {
                if (topology != (cell._faces.Length, cell._edges.Length, cell._vertices.Length))
                    return false;
                for (var i = 0; i < reference.Length; i++)
                {
                    var source = i == 0 ? cap : DrainLoopVertices(GetFace(reference[i]).Loops[0]);
                    var vertices = cell.DrainLoopVertices(cell.GetFace(new(i)).Loops[0]);
                    if (vertices.Length != source.Length || source.Any(id => vertices.Count(vertex =>
                            cell.GetVertex(vertex).Point.OffsetFrom(GetVertex(id).Point).Length <= resolution) != 1))
                        return false;
                }
                return true;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or InvalidOperationException or NotSupportedException)
        {
            return null;
        }

        (BrepFaceId[] Walls, BrepVertexId[] Corners)? ReadRim(BrepLoopId id)
        {
            var loop = GetLoop(id);
            if (loop is not { Vertex: null, TrimCount: 4, Edges.Length: 4 })
                return null;
            var walls = new BrepFaceId[4];
            for (var i = 0; i < walls.Length; i++)
            {
                var uses = GetRadialEdgeUses(loop.Edges[i].Edge);
                if (uses is not [var a, var b] || (a.Face == opening) == (b.Face == opening))
                    return null;
                walls[i] = a.Face == opening ? b.Face : a.Face;
            }
            var corners = DrainLoopVertices(id);
            return corners.Length == 4 && corners.Distinct().Count() == 4 && walls.Distinct().Count() == 4 ? (walls, corners) : null;
        }
    }

    private BrepVertexId[] DrainLoopVertices(BrepLoopId id)
    {
        var loop = GetLoop(id);
        if (loop.Vertex.HasValue || loop.Edges.Length != loop.TrimCount)
            return [];
        var corners = new BrepVertexId[loop.Edges.Length];
        for (var index = 0; index < corners.Length; index++)
        {
            var use = loop.Edges[index];
            var edge = GetEdge(use.Edge);
            if ((use.IsReversed ? edge.EndVertex : edge.StartVertex) is not { } start)
                return [];
            corners[index] = start;
        }
        return corners;
    }

    private bool TryReadDrainPocketLineage(Brep outerWall, Brep lining, Brep result, BrepFaceId[] slabFaces,
        BrepFaceId[] pocketFaces, PlanarCellSupport[] supports, Point3d origin, double wall, double resolution,
        CancellationToken cancellationToken, ShellLineage lineage)
    {
        if (ReadComponent(outerWall, slabFaces) is not { } outerOrigins || ReadComponent(lining, pocketFaces) is not { } liningOrigins)
            return false;

        // Compose appends the lining face table after the outer wall's table.
        (bool Offset, int Source)[][] faces = [.. outerOrigins, .. liningOrigins];
        var sourceEdges = new Dictionary<(int, int), int>();
        for (var index = 0; index < _edges.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (GetRadialEdgeUses(new(index)) is not [var a, var b] || a.Face == b.Face ||
                !sourceEdges.TryAdd(Ordered(a.Face.Index, b.Face.Index), index))
                return false;
        }

        var corners = Array.ConvertAll(_faces, face => face.Loops.ToArray().SelectMany(DrainLoopVertices).ToHashSet());
        var edges = new int[result._edges.Length][];
        for (var index = 0; index < edges.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (result.GetRadialEdgeUses(new(index)) is not [var a, var b] ||
                faces[a.Face.Index] is not [var first] || faces[b.Face.Index] is not [var second] || first.Source == second.Source)
                return false;
            if (sourceEdges.TryGetValue(Ordered(first.Source, second.Source), out var source))
                edges[index] = [source];
            else if (first.Offset && second.Offset && corners[first.Source].Overlaps(corners[second.Source]))
                // Both supports used to meet only at a vertex. The new split has no input edge.
                edges[index] = [];
            else
                return false;
        }
        lineage.ReadDrainPocket(faces, edges);
        return true;

        (bool Offset, int Source)[][]? ReadComponent(Brep component, BrepFaceId[] sources)
        {
            var wanted = new List<(PlanarCellSupport Plane, bool Offset, int Source)>(component._faces.Length);
            foreach (var id in sources)
            {
                var plane = supports[id.Index];
                wanted.Add((plane, false, id.Index));
                if (!plane.IsStationary)
                {
                    var shifted = ReverseDrainSupport(plane);
                    // The inner wall of the slab is the reversed inset; the outside of
                    // the lining is the reversed material support moved into the slab.
                    shifted = shifted with { Level = shifted.Level + wall };
                    wanted.Add((shifted, true, id.Index));
                }
            }
            var actual = component.ReadPlanarFaceSupports(new bool[component._faces.Length], origin, resolution,
                cancellationToken, allowHoles: true);
            var origins = new (bool, int)[actual.Length][];
            var seen = new HashSet<(bool, int)>();
            for (var index = 0; index < actual.Length; index++)
            {
                var plane = actual[index];
                if (wanted.Where(source => source.Plane.IsCoincidentWith(plane, resolution)).ToArray() is not [var match] ||
                    !seen.Add((match.Offset, match.Source)))
                    return null;
                origins[index] = [(match.Offset, match.Source)];
            }
            return seen.Count == wanted.Count ? origins : null;
        }

        static (int, int) Ordered(int a, int b) => a < b ? (a, b) : (b, a);
    }

    private static PlanarCellSupport ReverseDrainSupport(PlanarCellSupport support) =>
        support with { Normal = support.Normal.Scale(-1), Level = -support.Level };

    private sealed partial class ShellLineage
    {
        public void ReadDrainPocket((bool Offset, int Source)[][] faces, int[][] edges) => (Faces, Edges) = (faces, edges);
    }
}
