// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's offset/thin_features.rs and offset/offset_executive/extinct_branches.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private sealed record DetachedBranch(Brep Body, PlanarCellSupport Attachment, SupportOffsetLineage? Origins, BrepFaceId[] SourceFaces);
    private readonly record struct BranchCavity(Brep Cell, BranchCavityKind Kind, SupportOffsetLineage? Origins);
    private enum BranchCavityKind { Planar, Circular, Detached }

    private Brep? TryShellFootprintBranches(double wall, double tolerance, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (!_faces.Any(face => face.Loops.Length > 1))
            return null;
        var (origin, resolution) = ReadPlanarCellFrame(wall, tolerance);
        if (ReadFootprintStock(origin, resolution, tolerance, lineage is not null, cancellationToken) is not { } footprint)
            return null;
        var (stock, branches, exterior, stockOrigins) = footprint;
        var supports = stock.ReadPlanarFaceSupports(new bool[stock._faces.Length], origin, resolution, cancellationToken);
        if (!stock.IsConvexCell(supports, origin, resolution, cancellationToken))
            return null;
        var groups = lineage is null ? null : new int[supports.Length];
        var planes = GroupCoincidentSupports(supports, resolution, groups)!;
        stock.RequireInwardClearance(wall, [], cancellationToken);
        RefuseMeetingBranchInsets(branches, origin, wall, resolution, cancellationToken);
        var extensions = new List<(BranchCavity Cavity, PlanarCellSupport Attachment, Bounds3d Bounds)>();
        foreach (var branch in branches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (BuildBranchCavity(branch, planes, origin, wall, tolerance, resolution, cancellationToken) is not { } extension)
                continue;
            var bounds = extension.Cell.GetBounds(modelTolerance: tolerance);
            if (extensions.Any(other => (extension.Kind != BranchCavityKind.Planar || other.Cavity.Kind != BranchCavityKind.Planar) &&
                BranchBoundsMeet(bounds, other.Bounds)))
                throw new NotSupportedException("The curved branch extensions could not be separated.");
            extensions.Add((extension, branch.Attachment, bounds));
        }

        // A pinched conic rim interrupts the joined inset shell. Closed cells above those rims
        // survive the inset and shell difference in the pinned kernel.
        var isolated = extensions.Where(branch => branch.Cavity.Kind == BranchCavityKind.Detached)
            .Select(branch => (branch.Cavity.Cell, branch.Cavity.Origins)).ToArray();
        if (isolated.Length > 0)
            return InstallFootprintCavities(exterior, isolated, tolerance, cancellationToken, lineage);

        List<int>? emitted = lineage is null ? null : [];
        var cavity = BrepPrimitives.BuildPlanarCell(planes, origin, -wall, tolerance, resolution, cancellationToken, emitted);
        SupportOffsetLineage? cavityOrigins = null;
        if (stockOrigins is not null)
        {
            var sources = new SupportOffsetLineage();
            sources.ReadPlanar(stock, cavity, groups!, emitted!);
            cavityOrigins = sources.From(stockOrigins);
        }
        foreach (var extension in extensions.Where(branch => branch.Cavity.Kind == BranchCavityKind.Planar))
            cavity = JoinPlanarBranch(cavity, extension.Cavity, tolerance, cancellationToken, ref cavityOrigins);
        foreach (var extension in extensions.Where(branch => branch.Cavity.Kind == BranchCavityKind.Circular))
        {
            var selection = cavityOrigins is null ? null : new SupportOffsetLineage();
            cavity = cavity.JoinCircularBranch(extension.Cavity.Cell, extension.Attachment, origin, wall, tolerance,
                resolution, cancellationToken, selection);
            if (selection is not null)
            {
                var joined = new SupportOffsetLineage([..cavityOrigins!.Faces!, ..extension.Cavity.Origins!.Faces!],
                    [..cavityOrigins.Edges!, ..extension.Cavity.Origins.Edges!]);
                cavityOrigins = selection.From(joined);
            }
        }
        return InstallFootprintCavities(exterior, [(cavity, cavityOrigins)], tolerance, cancellationToken, lineage);
    }

    private (Brep Stock, List<DetachedBranch> Branches, BrepFaceUse[] Exterior, SupportOffsetLineage? Origins)? ReadFootprintStock(
        Point3d origin, double resolution, double tolerance, bool trackOrigins, CancellationToken cancellationToken)
    {
        var baseFaces = (BrepFace[])_faces.Clone();
        var removed = new HashSet<BrepFaceId>();
        var branches = new List<DetachedBranch>();
        for (var i = 0; i < _faces.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (face.Loops.Length <= 1)
                continue;
            var support = new BrepFaceId(i);
            if (ReadRoundPlane(support, origin, tolerance) is not { } plane)
                return null;
            var attachment = new PlanarCellSupport(plane.Normal, plane.Level, false);
            foreach (var footprint in face.Loops[1..])
            {
                if (branches.Count == 16 ||
                    ReadFootprintComponent(support, footprint, attachment, origin, resolution, cancellationToken) is not { } component ||
                    component.Any(removed.Contains))
                    return null;
                removed.UnionWith(component);
                var origins = trackOrigins ? new SupportOffsetLineage() : null;
                var detached = CapFootprintBranch(support, footprint, component, tolerance, origins);
                if (!detached.IsManifoldSolid)
                    return null;
                branches.Add(new(detached, attachment, origins, component));
            }
            baseFaces[i] = face.WithLoops([face.Loops[0]]);
        }

        var exterior = Enumerable.Range(0, _faces.Length).Select(i => new BrepFaceId(i))
            .Select(ReadOutwardFaceUse).ToArray();
        var stockOrigins = trackOrigins ? new SupportOffsetLineage() : null;
        var stock = CreateFootprintSolid(baseFaces, _loops, exterior.Where(use => !removed.Contains(use.Face)).ToArray(), tolerance,
            stockOrigins);
        return stock.IsManifoldSolid ? (stock, branches, exterior, stockOrigins) : null;
    }

    private static Brep JoinPlanarBranch(Brep cavity, BranchCavity extension, double tolerance, CancellationToken cancellationToken,
        ref SupportOffsetLineage? origins)
    {
        var union = origins is null ? null : new ShellLineage(outerOffset: false, origins, extension.Origins);
        var joined = BooleanCore(cavity, extension.Cell, BrepBooleanOperation.Union, tolerance, cancellationToken, union);
        var compaction = union is null ? null : new CompactionLineage(joined._faces.Length, joined._edges.Length);
        var cleaned = joined.RemoveRedundantTopologyCore([], [], joinPlanarSplineEdges: true, cancellationToken, compaction);
        if (union is not null)
        {
            if (union.Faces is not { } faces || union.Edges is not { } edges)
                throw new NotSupportedException("The planar branch union did not report topology origins.");
            var sources = new SupportOffsetLineage(Array.ConvertAll(faces, face => face.Select(x => x.Source).ToArray()), edges);
            var (compactFaces, compactEdges) = compaction!.Read(cleaned);
            origins = new SupportOffsetLineage(compactFaces, compactEdges).From(sources);
        }
        return cleaned;
    }

    private Brep InstallFootprintCavities(BrepFaceUse[] exterior, (Brep Cell, SupportOffsetLineage? Origins)[] cavities, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        var inside = new BrepFaceUse[cavities.Length][];
        var offset = _faces.Length;
        for (var i = 0; i < cavities.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var cavity = cavities[i].Cell;
            if (!cavity.IsManifoldSolid || cavity.GetMaterialCensus() != (1, 0))
                throw new InvalidOperationException("A footprint cavity is not a closed cell.");
            var uses = new BrepFaceUse[cavity._faces.Length];
            for (var j = 0; j < uses.Length; j++)
            {
                var use = cavity.ReadOutwardFaceUse(new(j));
                uses[j] = new(new(offset + j), !use.IsReversed);
            }
            offset += uses.Length;
            inside[i] = uses;
        }
        var pair = BrepStitcher.Compose([this, .. cavities.Select(cavity => cavity.Cell)]);
        lineage?.ReadFootprintCavities(this, cavities);
        return BuildNestedWall(pair, exterior, inside, tolerance, cancellationToken);
    }

    private BrepFaceId[]? ReadFootprintComponent(BrepFaceId support, BrepLoopId footprint, PlanarCellSupport plane,
        Point3d origin, double resolution, CancellationToken cancellationToken)
    {
        var loop = GetLoop(footprint);
        if (loop.Edges.IsEmpty || loop.TrimCount != loop.Edges.Length)
            return null;
        var boundary = loop.Edges.ToArray().Select(use => use.Edge).ToHashSet();
        var component = new HashSet<BrepFaceId>();
        var pending = new Queue<BrepFaceId>();
        foreach (var edge in boundary)
        {
            var uses = GetRadialEdgeUses(edge);
            if (uses.Length != 2 || uses[0].Face != support && uses[1].Face != support || uses[0].Face == uses[1].Face)
                return null;
            var neighbor = uses[0].Face == support ? uses[1].Face : uses[0].Face;
            if (component.Add(neighbor))
                pending.Enqueue(neighbor);
        }
        var reachesAbove = false;
        while (pending.TryDequeue(out var face))
        {
            cancellationToken.ThrowIfCancellationRequested();
            // A bore lies on the other side of its footprint. Positive spline weights
            // let the control net bound the entire support on the outward side.
            foreach (var point in GetFace(face).Surface.ControlPoints)
            {
                var height = plane.Normal.Dot(point.OffsetFrom(origin)) - plane.Level;
                if (height < -resolution)
                    return null;
                reachesAbove |= height > resolution;
            }
            foreach (var id in GetFace(face).Loops)
                foreach (var use in GetLoop(id).Edges)
                {
                    if (boundary.Contains(use.Edge))
                        continue;
                    var radial = GetRadialEdgeUses(use.Edge);
                    if (radial.Length != 2)
                        return null;
                    var neighbor = radial[0].Face == face ? radial[1].Face : radial[0].Face;
                    if (neighbor == support)
                        return null;
                    if (component.Add(neighbor))
                        pending.Enqueue(neighbor);
                }
            if (component.Count > _faces.Length / 2)
                return null;
        }
        return reachesAbove && component.Count >= 2 ? component.OrderBy(face => face.Index).ToArray() : null;
    }

    private Brep CapFootprintBranch(BrepFaceId support, BrepLoopId footprint, BrepFaceId[] component, double tolerance,
        SupportOffsetLineage? selection, bool enclosesVoid = false)
    {
        var loop = GetLoop(footprint);
        var trims = new BrepTrim[loop.TrimCount];
        for (var i = 0; i < trims.Length; i++)
        {
            var old = loop.GetTrim(trims.Length - 1 - i);
            trims[i] = old with { IsReversed = !old.IsReversed };
        }
        var reversed = !ReadOutwardFaceUse(support).IsReversed;
        var cap = GetFace(support).WithLoops([new(_loops.Length)], firstSideIsReversed: reversed).WithMassAttribute(null);
        BrepFaceUse[] sides = [.. component.Select(ReadOutwardFaceUse), new(new(_faces.Length), reversed)];
        if (enclosesVoid)
            for (var i = 0; i < sides.Length; i++)
                sides[i] = sides[i] with { IsReversed = !sides[i].IsReversed };
        return CreateFootprintSolid([.. _faces, cap], [.. _loops, new(trims)], sides, tolerance, selection, support);
    }

    private Brep CreateFootprintSolid(BrepFace[] faces, BrepLoop[] loops, BrepFaceUse[] outside, double tolerance,
        SupportOffsetLineage? selection = null, BrepFaceId? temporaryCapSource = null)
    {
        var keep = new bool[faces.Length];
        foreach (var use in outside)
            keep[use.Face.Index] = true;
        var inside = Array.ConvertAll(outside, use => use with { IsReversed = !use.IsReversed });
        var uncropped = new Brep(_vertices, _edges, loops, faces,
            [new(new(0), outside), new(new(1), inside)], [new(true, [new(0)]), new(false, [new(1)])], tolerance);
        var body = BrepStitcher.KeepFaces(uncropped, keep, out var edgeMap, out _, keepWires: false);
        selection?.ReadSelection(keep, edgeMap, body._edges.Length, temporaryCapSource);
        return body;
    }

    private static bool BranchBoundsMeet(Bounds3d a, Bounds3d b) =>
        a.Min.X <= b.Max.X && b.Min.X <= a.Max.X &&
        a.Min.Y <= b.Max.Y && b.Min.Y <= a.Max.Y &&
        a.Min.Z <= b.Max.Z && b.Min.Z <= a.Max.Z;

    private static BranchCavity? BuildBranchCavity(DetachedBranch branch, PlanarCellSupport[] basePlanes, Point3d origin,
        double wall, double tolerance, double resolution, CancellationToken cancellationToken, bool rejectUnseparatedWalls = false)
    {
        var stock = branch.Body;
        if (stock.ReadFootprintConic(branch.Attachment.Normal, tolerance) is { } conic)
            return BuildCurvedBranchCell(conic, branch, basePlanes, origin, wall, tolerance, resolution);

        var planes = stock.ReadPlanarFaceSupports(new bool[stock._faces.Length], origin, resolution, cancellationToken);
        if (!stock.IsConvexCell(planes, origin, resolution, cancellationToken))
            throw new NotSupportedException("A planar footprint branch must bound a convex cell.");
        var consumed = stock.IsPlanarBranchConsumed(planes, wall, rejectUnseparatedWalls ? tolerance : 0,
            cancellationToken, out var unseparated);
        if (consumed)
            return null;
        if (unseparated)
            throw new InvalidOperationException("The positive branch width cannot separate its displaced walls at the offset tolerance.");
        var attachment = branch.Attachment;
        planes[^1] = new(attachment.Normal.Scale(-1), wall - attachment.Level, true);

        List<int>? emitted = branch.Origins is null ? null : [];
        var cell = BrepPrimitives.BuildPlanarCell(planes, origin, -wall, tolerance, resolution, cancellationToken, emitted);
        foreach (var plane in basePlanes)
        {
            if (plane.IsCoincidentWith(attachment, resolution))
                continue;
            foreach (var vertex in cell._vertices)
                if (plane.Normal.Dot(vertex.Point.OffsetFrom(origin)) >= plane.Level - wall - resolution)
                    throw new NotSupportedException("The branch cavity reaches a neighboring base wall.");
        }
        SupportOffsetLineage? origins = null;
        if (branch.Origins is { } source)
        {
            var sources = new SupportOffsetLineage();
            sources.ReadPlanar(stock, cell, Enumerable.Range(0, planes.Length).ToArray(), emitted!);
            origins = sources.From(source);
        }
        return new(cell, BranchCavityKind.Planar, origins);
    }
}
