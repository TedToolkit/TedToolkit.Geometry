// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the coplanar step-wall case in offset/offset_geometry_creation.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private readonly record struct SteppedPartition(BrepFaceId Parent, BrepFaceUse Face, StepProfileEdge[] Boundary);
    private readonly record struct StepProfileEdge(BrepTrim Trim, BSplineCurve Curve, BrepVertexId Start,
        BrepVertexId End, Circle3d? Circle, bool FullCircle);
    private readonly record struct StepCap(BrepFaceUse Side, PlanarSurface3d Chart, List<BrepLoopId> Loops, bool Moved);

    private Brep? TryMoveCurvedPartitions(ReadOnlySpan<BrepFaceId> selection, bool[] stationary, double distance,
        double tolerance, CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        if (!_faces.Any(face => face.Loops.Length > 1))
            return null;
        var (origin, resolution) = ReadPlanarCellFrame(distance, tolerance);
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var roof = new BrepFaceId(i);
            var face = GetFace(roof);
            if (face.Loops.Length < 2 || ReadRoundPlane(roof, origin, tolerance) is not { } plane ||
                ReadSteppedPartitions(roof, new(plane.Normal, plane.Level, false), origin, tolerance, resolution,
                    cancellationToken) is not { } partitions ||
                !partitions.Any(partition => partition.Boundary.Any(edge => !IsAffineBooleanEdge(edge.Curve))))
                continue;
            var interiorFaces = partitions.Select(partition => partition.Face.Face).ToHashSet();
            var applies = true;
            foreach (var selected in selection)
                applies &= selected == roof || interiorFaces.Contains(selected);
            if (!applies)
                continue;

            var faces = (BrepFace[])_faces.Clone();
            faces[i] = face.WithLoops([face.Loops[0]]).WithMassAttribute(null);
            var sides = Enumerable.Range(0, faces.Length).Select(index => new BrepFaceId(index))
                .Where(id => !interiorFaces.Contains(id)).Select(ReadOutwardFaceUse).ToArray();
            var stockOrigins = lineage is null ? null : new SupportOffsetLineage();
            var stock = CreateFootprintSolid(faces, _loops, sides, tolerance, stockOrigins);
            if (stock._edges.Any(edge => !IsAffineBooleanEdge(edge.Curve)))
                continue;
            var stockRoof = Array.FindIndex(sides, side => side.Face == roof);
            var stay = new bool[stock._faces.Length];
            Array.Fill(stay, true);
            stay[stockRoof] = false;
            var supports = stock.ReadPlanarFaceSupports(stay, origin, resolution, cancellationToken);
            var groups = lineage is null ? null : new int[supports.Length];
            if (!stock.IsConvexCell(supports, origin, resolution, cancellationToken) ||
                GroupCoincidentSupports(supports, resolution, groups) is not { } grouped)
                return null;

            var roofShift = stationary[i] ? 0 : distance;
            List<int>? emitted = lineage is null ? null : [];
            var moved = roofShift == 0 ? stock
                : BrepPrimitives.BuildPlanarCell(grouped, origin, roofShift, tolerance, resolution, cancellationToken, emitted);
            if (lineage is not null)
            {
                if (roofShift != 0)
                {
                    var translated = new SupportOffsetLineage();
                    translated.ReadPlanar(stock, moved, groups!, emitted!);
                    stockOrigins = translated.From(stockOrigins!);
                }
                lineage.Set(stockOrigins!.Faces!, stockOrigins.Edges!);
            }
            var roofPlane = new PlanarCellSupport(plane.Normal, plane.Level + roofShift, false);
            if (partitions.All(partition => stationary[partition.Face.Face.Index] == stationary[i]))
            {
                if (lineage is not null)
                {
                    var merged = roofShift == 0 ? stockRoof : emitted!.IndexOf(groups![stockRoof]);
                    var sources = lineage.Faces![merged];
                    lineage.Faces[merged] = [..sources.Concat(partitions.Select(partition => partition.Face.Face.Index)).Distinct().Order()];
                }
                return moved;
            }
            return moved.AddPartitionSteps(roof, partitions, stationary, this, grouped, roofPlane, origin, distance,
                tolerance, resolution, cancellationToken, lineage);
        }
        return null;
    }

    private SteppedPartition[]? ReadSteppedPartitions(BrepFaceId roof, PlanarCellSupport plane, Point3d origin,
        double tolerance, double resolution, CancellationToken cancellationToken)
    {
        var partitions = new List<SteppedPartition>();
        var visited = new HashSet<BrepFaceId> { roof };
        var pending = new Queue<BrepFaceId>();
        pending.Enqueue(roof);
        while (pending.TryDequeue(out var parent))
        foreach (var hole in GetFace(parent).Loops[1..])
        {
            cancellationToken.ThrowIfCancellationRequested();
            var ring = GetLoop(hole);
            if (ring.TrimCount == 0 || ring.TrimCount != ring.Edges.Length)
                return null;
            var perimeter = new HashSet<BrepEdgeId>();
            BrepFaceId? interior = null;
            foreach (var use in ring.Edges)
            {
                var radial = GetRadialEdgeUses(use.Edge);
                if (!perimeter.Add(use.Edge) || radial.Length != 2 || radial[0].Face == radial[1].Face)
                    return null;
                var neighbor = radial[0].Face == parent ? radial[1].Face : radial[1].Face == parent ? radial[0].Face : parent;
                if (interior is { } owner && owner != neighbor)
                    return null;
                interior = neighbor;
            }
            if (interior is not { } disk || !visited.Add(disk) ||
                ReadRoundPlane(disk, origin, tolerance) is not { } cap ||
                !plane.IsCoincidentWith(new(cap.Normal, cap.Level, false), resolution))
                return null;
            var diskLoops = GetFace(disk).Loops;
            if (diskLoops.IsEmpty || GetLoop(diskLoops[0]) is not { } loop || loop.TrimCount != perimeter.Count)
                return null;
            var boundary = new StepProfileEdge[loop.TrimCount];
            for (var i = 0; i < boundary.Length; i++)
            {
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } id || !perimeter.Remove(id) ||
                    GetEdge(id) is not { StartVertex: { } start, EndVertex: { } end } edge)
                    return null;
                BSplineCurve section;
                try
                {
                    section = BrepCurveGeometry.ToBoundedSpline(edge, 0).Reparameterize(edge.Interval);
                }
                catch (Exception error) when (error is ArithmeticException or NotSupportedException)
                {
                    return null;
                }
                foreach (var point in section.ControlPoints)
                    if (Math.Abs(plane.Normal.Dot(point.OffsetFrom(origin)) - plane.Level) > tolerance)
                        return null;
                var circular = section.TryReadOffsetCircle(tolerance / 8, out var circle, out var sweep) &&
                    circle.Frame.ZAxis.Cross(plane.Normal).Length <= 1e-12;
                boundary[i] = new(trim, section, start, end, circular ? circle : null, circular && sweep == Math.Tau);
            }
            partitions.Add(new(parent, ReadOutwardFaceUse(disk), boundary));
            pending.Enqueue(disk);
        }
        return partitions.ToArray();
    }

    private Brep AddPartitionSteps(BrepFaceId originalRoof, SteppedPartition[] partitions, bool[] stationary, Brep original,
        PlanarCellSupport[] supports, PlanarCellSupport roofPlane, Point3d origin, double distance, double tolerance,
        double resolution, CancellationToken cancellationToken, SupportOffsetLineage? lineage)
    {
        var roofIndex = Enumerable.Range(0, _faces.Length).Single(i => ReadRoundPlane(new(i), origin, tolerance) is { } c &&
            roofPlane.IsCoincidentWith(new(c.Normal, c.Level, false), 4 * resolution));
        var roof = _faces[roofIndex];
        var chart = ReadAxialCapPlane(roof, tolerance, allowCapRoundoff: false) ??
            throw new NotSupportedException("The roof of a curved step lacks an affine chart.");
        var sides = Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i))).ToList();
        var root = new StepCap(sides[roofIndex], chart, roof.Loops.ToArray().ToList(), !stationary[originalRoof.Index]);
        var caps = new List<StepCap> { root };
        var faceCaps = new Dictionary<BrepFaceId, StepCap> { [originalRoof] = root };
        var vertices = _vertices.ToList();
        var edges = _edges.ToList();
        var loops = _loops.ToList();
        var faces = _faces.ToList();
        var faceSources = lineage?.Faces!.ToList();
        var edgeSources = lineage?.Edges!.ToList();
        var direction = roofPlane.Normal;
        foreach (var partition in partitions)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var parent = faceCaps[partition.Parent];
            var moved = !stationary[partition.Face.Face.Index];
            if (moved == parent.Moved)
            {
                // A common supporting plane absorbs this partition. Its inner boundaries
                // still get compared with the shared plane when they are visited.
                faceCaps.Add(partition.Face.Face, parent);
                if (faceSources is not null)
                {
                    var index = parent.Side.Face.Index;
                    faceSources[index] = [..faceSources[index].Append(partition.Face.Face.Index).Distinct().Order()];
                }
                continue;
            }
            var toRoof = direction.Scale(parent.Moved ? distance : 0);
            var toDisk = direction.Scale(moved ? distance : 0);
            var step = toDisk.Subtract(toRoof);
            var roofTransform = Transform3d.Identity.Translate(toRoof);
            var diskTransform = Transform3d.Identity.Translate(toDisk);
            var parentBounds = faces[parent.Side.Face.Index].Surface.ActiveSurfaceBounds;
            var roofTrims = new BrepTrim[partition.Boundary.Length];
            var diskTrims = new BrepTrim[partition.Boundary.Length];
            var vertexPairs = new Dictionary<BrepVertexId, (BrepVertexId AtRoof, BrepVertexId AtDisk, BrepEdgeId Rail)>();
            var reverseLoop = !partition.Face.IsReversed ^ parent.Side.IsReversed;
            for (var i = 0; i < partition.Boundary.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var boundary = partition.Boundary[i];
                RequireStepRoom(boundary, supports, direction, origin, toRoof, toDisk, resolution);
                var first = Station(boundary.Start);
                var last = Station(boundary.End);
                var roofEdge = AddRim(boundary.Curve, roofTransform, first.AtRoof, last.AtRoof);
                var diskEdge = AddRim(boundary.Curve, diskTransform, first.AtDisk, last.AtDisk);
                if (edgeSources is not null)
                {
                    var source = boundary.Trim.Edge!.Value.Index;
                    edgeSources.Add([source]);
                    edgeSources.Add([source]);
                }
                var parameters = ProjectControlBoundary(edges[roofEdge.Index], parent.Chart, parentBounds, roofEdge);
                var roofIndexInLoop = reverseLoop ? roofTrims.Length - 1 - i : i;
                roofTrims[roofIndexInLoop] = new(roofEdge, null, boundary.Trim.IsReversed ^ reverseLoop, parameters);
                diskTrims[i] = boundary.Trim with { Edge = diskEdge };

                var profile = (BSplineCurve)edges[roofEdge.Index].Curve;
                var surface = BSplineSurface.CreateExtrusion(profile, step, SurfaceParameterAxis.V);
                var (a, b) = surface.DomainU;
                var range = new ParameterInterval(a, b);
                BrepEdgeUse[] wall =
                [
                    new(roofEdge, false, new LineSegment3d(new(a, 0, 0), new(b, 0, 0)).ToBSplineCurve().Reparameterize(range)),
                    new(last.Rail, false, new LineSegment3d(new(b, 0, 0), new(b, 1, 0)).ToBSplineCurve()),
                    new(diskEdge, true, new LineSegment3d(new(a, 1, 0), new(b, 1, 0)).ToBSplineCurve().Reparameterize(range)),
                    new(first.Rail, true, new LineSegment3d(new(a, 0, 0), new(a, 1, 0)).ToBSplineCurve()),
                ];
                var outwardWallReversed = boundary.Trim.IsReversed ^ partition.Face.IsReversed;
                var label = boundary.Circle is { } circle
                    ? new CylinderFaceLabel(circle.Frame.Translate(toRoof), circle.Radius) : null;
                sides.Add(new(new(faces.Count), outwardWallReversed));
                faces.Add(new(surface, [new(loops.Count)], outwardWallReversed, surfaceLabel: label));
                faceSources?.Add([]);
                loops.Add(new BrepLoop(wall));
            }
            parent.Loops.Add(new(loops.Count));
            loops.Add(new(roofTrims));
            var side = new BrepFaceUse(new(faces.Count), partition.Face.IsReversed);
            var capFace = MapFace(original.GetFace(partition.Face.Face), diskTransform, reverse: false)
                .WithLoops([new(loops.Count)], firstSideIsReversed: side.IsReversed).WithMassAttribute(null);
            var capChart = ReadAxialCapPlane(capFace, tolerance, allowCapRoundoff: false) ??
                throw new NotSupportedException("A moved partition lacks an affine chart.");
            var cap = new StepCap(side, capChart, [new(loops.Count)], moved);
            sides.Add(side);
            faces.Add(capFace);
            faceSources?.Add([partition.Face.Face.Index]);
            caps.Add(cap);
            faceCaps.Add(partition.Face.Face, cap);
            loops.Add(new(diskTrims));

            (BrepVertexId AtRoof, BrepVertexId AtDisk, BrepEdgeId Rail) Station(BrepVertexId id)
            {
                if (vertexPairs.TryGetValue(id, out var existing))
                    return existing;
                var vertex = original.GetVertex(id);
                var a = new BrepVertexId(vertices.Count);
                var b = new BrepVertexId(vertices.Count + 1);
                var start = vertex.Point.Along(toRoof, 1);
                var end = vertex.Point.Along(toDisk, 1);
                vertices.Add(vertex with { Point = start });
                vertices.Add(vertex with { Point = end });
                var rail = new BrepEdgeId(edges.Count);
                edges.Add(new(new LineSegment3d(start, end), new(0, 1), a, b));
                edgeSources?.Add([]);
                vertexPairs.Add(id, (a, b, rail));
                return (a, b, rail);
            }
        }
        foreach (var cap in caps)
        {
            var index = cap.Side.Face.Index;
            faces[index] = faces[index].WithLoops([.. cap.Loops]).WithMassAttribute(null);
        }
        var outward = sides.ToArray();
        var reversed = Array.ConvertAll(outward, side => side with { IsReversed = !side.IsReversed });
        var solid = new Brep([.. vertices], [.. edges], [.. loops], [.. faces],
            [new(new(0), outward), new(new(1), reversed)], [new(true, [new(0)]), new(false, [new(1)])], tolerance);
        if (!solid.IsManifoldSolid || solid.CheckTopology(cancellationToken).Length != 0 ||
            caps.Any(cap => solid.CheckFaceLoops(cap.Side.Face, checkIntersections: true, cancellationToken).Length != 0))
            throw new InvalidOperationException("The curved steps do not form a closed boundary.");
        if (lineage is not null)
            lineage.Set(faceSources!.ToArray(), edgeSources!.ToArray());
        return solid;

        BrepEdgeId AddRim(BSplineCurve section, Transform3d transform, BrepVertexId first, BrepVertexId last)
        {
            var curve = (BSplineCurve)MapCurve(section, transform);
            var id = new BrepEdgeId(edges.Count);
            edges.Add(new(curve, new(curve.DomainStart, curve.DomainEnd), first, last));
            return id;
        }
    }

    private static void RequireStepRoom(StepProfileEdge edge, PlanarCellSupport[] supports, Vector3d direction,
        Point3d origin, Vector3d toRoof, Vector3d toDisk, double resolution)
    {
        foreach (var support in supports)
        {
            if (!support.IsStationary)
                continue;
            var normal = support.Normal;
            var maximum = double.NegativeInfinity;
            if (edge.FullCircle && edge.Circle is { } circle)
                maximum = normal.Dot(circle.Center.OffsetFrom(origin)) + circle.Radius * normal.Cross(direction).Length;
            else
                foreach (var point in edge.Curve.ControlPoints)
                    maximum = Math.Max(maximum, normal.Dot(point.OffsetFrom(origin)));
            maximum += Math.Max(normal.Dot(toRoof), normal.Dot(toDisk));
            if (!(maximum < support.Level - resolution))
                throw new InvalidOperationException("A curved step reaches an adjoining stock boundary.");
        }
    }
}
