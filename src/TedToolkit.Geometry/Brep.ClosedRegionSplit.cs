// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the closed-shell repartition in SolidCore's topology/brep/p6.rs.

namespace TedToolkit.Geometry;

/// <summary>The repartitioned body and the shell and region allocated for the selected face side.</summary>
/// <param name="Body">The resulting immutable body.</param>
/// <param name="NewShell">The new shell on the selected side.</param>
/// <param name="NewRegion">The newly allocated region, which can become the exterior.</param>
public sealed record BrepRegionSplitResult(Brep Body, BrepShellId NewShell, BrepRegionId NewRegion);

public sealed partial class Brep
{
    private static readonly Vector3d[] SplitRegionRayDirections = [new(1, 1, 1), new(-.47, 1, .23), new(.37, -.53, -1)];

    /// <summary>Partitions one region by a closed boundary whose two sides currently belong to the same shell.</summary>
    /// <param name="seed">The oriented face side that moves to the new shell.</param>
    /// <param name="findExterior">Whether to identify the unbounded half when splitting the exterior region.</param>
    /// <param name="cancellationToken">Cancels radial traversal and shell classification.</param>
    /// <returns>The edited body, or null if the sides are already separate, the boundary is open, or placement cannot be resolved.</returns>
    /// <remarks>Geometry, shell IDs and the IDs of their members are retained. If a new region takes over the exterior,
    /// it occupies region ID zero and the former exterior moves to the vacated region ID. The split can redistribute
    /// attached wires and neighboring shells. The new region is material unless it becomes the exterior. For a subsequent
    /// split of a piece joined only at vertices, its material flag is opposite that of its adjacent region.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside this body.</exception>
    /// <exception cref="OperationCanceledException">The edit was canceled.</exception>
    public BrepRegionSplitResult? SplitClosedRegion(BrepFaceUse seed, bool findExterior = true,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        _ = RequireFaceForQuery(seed.Face);
        if (SplitClosedRegionCore(seed, findExterior, 0, cancellationToken) is not { } split)
            return null;
        var published = split.Body.PutSplitExteriorFirst(cancellationToken).ReanchorAuthoredRadialUses(cancellationToken);
        return new(published, split.NewShell, published.GetShell(split.NewShell).Region);
    }

    private BrepRegionSplitResult? SplitClosedRegionCore(BrepFaceUse seed, bool findExterior, int depth,
        CancellationToken cancellationToken, bool retainDisconnectedComponents = false)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var sideShells = ReadFaceSideShells();
        var oldIndex = sideShells[SideIndex(seed)];
        if (oldIndex < 0 || oldIndex != sideShells[SideIndex(Opposite(seed))] || HasLaminaEdge(seed.Face))
            return null;

        var groups = GroupRadialFaceSides(cancellationToken);
        var groupOf = new int[sideShells.Length];
        for (var g = 0; g < groups.Length; g++)
            foreach (var side in groups[g])
                groupOf[SideIndex(side)] = g;
        var selected = groupOf[SideIndex(seed)];
        var opposite = groupOf[SideIndex(Opposite(seed))];
        if (selected == opposite || groups[selected].Any(side => sideShells[SideIndex(side)] != oldIndex) ||
            groups[opposite].Any(side => sideShells[SideIndex(side)] != oldIndex))
            return null;

        var oldId = new BrepShellId(oldIndex);
        var shell = GetShell(oldId);
        var oldRegion = GetRegion(shell.Region);
        var newId = new BrepShellId(_shells.Length);
        var newRegionId = new BrepRegionId(_regions.Length);
        var pending = new List<int>();
        var seen = new HashSet<int> { selected, opposite };
        foreach (var side in shell.Faces)
        {
            var group = groupOf[SideIndex(side)];
            if (seen.Add(group))
                pending.Add(group);
        }

        var moves = new bool[groups.Length];
        moves[selected] = true;
        HashSet<int>? paired = null;
        var innerIsNew = false;
        var redistribute = pending.Count != 0 || !shell.WireEdges.IsEmpty || oldRegion.Shells.Length > 1;
        var testExterior = findExterior && oldRegion.IsExterior;
        var oldWires = new List<BrepEdgeId>();
        var newWires = new List<BrepEdgeId>();
        var oldMembers = new List<BrepShellId>();
        var newMembers = new List<BrepShellId> { newId };
        var shells = new BrepShell[_shells.Length + 1];
        _shells.CopyTo(shells, 0);

        if (redistribute || testExterior)
        {
            var boundary = groups[selected].Where(side => groupOf[SideIndex(Opposite(side))] != selected)
                .Select(side => side.Face.Index).ToArray();
            var rays = new ShellContainmentSearch(this, cancellationToken);
            try
            {
                if (!TryChooseInnerSide(rays, groups[selected], boundary, cancellationToken, out innerIsNew))
                    return null;
                foreach (var group in pending)
                {
                    if (groups[group].Any(side => sideShells[SideIndex(side)] != oldIndex) ||
                        !TryLocateShell(rays, groups[group], [], null, boundary, out var inside))
                        return null;
                    moves[group] = inside == innerIsNew;
                }
                if (retainDisconnectedComponents && oldRegion.IsExterior && pending.Count >= 2)
                    paired = AssignDisconnectedSheetSides(groups, groupOf, pending, selected, moves, innerIsNew, cancellationToken);
                if (!TryDistributeSplitWires(rays, shell.WireEdges, boundary, innerIsNew, oldWires, newWires, cancellationToken))
                    return null;
                foreach (var member in oldRegion.Shells)
                {
                    if (member == oldId)
                    {
                        oldMembers.Add(member);
                        continue;
                    }
                    var item = GetShell(member);
                    if (!TryLocateShell(rays, item.Faces, item.WireEdges, item.Vertex, boundary, out var inside, nesting: true))
                        return null;
                    if (inside == innerIsNew)
                    {
                        newMembers.Add(member);
                        shells[member.Index] = new(newRegionId, item.Faces.ToArray(), item.WireEdges.ToArray(), item.Vertex);
                    }
                    else
                        oldMembers.Add(member);
                }
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return null;
            }
        }
        else
            oldMembers.Add(oldId);

        if (redistribute && !innerIsNew)
        {
            var index = oldMembers.IndexOf(oldId);
            if (index > 0)
            {
                oldMembers.RemoveAt(index);
                oldMembers.Insert(0, oldId);
            }
        }

        var moved = new List<BrepFaceUse>();
        var remaining = new List<BrepFaceUse>();
        foreach (var side in shell.Faces)
            (moves[groupOf[SideIndex(side)]] ? moved : remaining).Add(side);
        shells[oldIndex] = new(shell.Region, remaining.ToArray(), oldWires.ToArray());
        shells[newId.Index] = new(newRegionId, moved.ToArray(), newWires.ToArray());
        var regions = new BrepRegion[_regions.Length + 1];
        _regions.CopyTo(regions, 0);
        var moveExterior = testExterior && !innerIsNew;
        regions[shell.Region.Index] = new(oldRegion.IsExterior && !moveExterior, oldMembers.ToArray(), oldRegion.IsVoid && !moveExterior);
        regions[newRegionId.Index] = new(moveExterior, newMembers.ToArray());
        var radial = new BrepEdgeUseReference[]?[_edges.Length];
        for (var i = 0; i < radial.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            radial[i] = GetRadialEdgeUses(new(i)).ToArray();
        }
        var body = new Brep(_vertices, _edges, _loops, _faces, shells, regions, radial, tolerance: Tolerance);

        if (depth < 16)
            foreach (var group in pending)
            {
                if (paired?.Contains(group) == true)
                    continue;
                var piece = groups[group][0];
                if (body.SplitClosedRegionCore(piece, findExterior, depth + 1, cancellationToken) is not { } nested)
                    continue;
                body = nested.Body;
                var mate = Opposite(piece);
                var adjacentShell = body.GetShell(new(body.ReadFaceSideShells()[SideIndex(mate)]));
                var adjacent = body.GetRegion(adjacentShell.Region);
                var nestedRegions = (BrepRegion[])body._regions.Clone();
                var created = body.GetRegion(nested.NewRegion);
                nestedRegions[nested.NewRegion.Index] = new(created.IsExterior, created.Shells.ToArray(), !adjacent.IsVoid);
                body = new(_vertices, _edges, _loops, _faces, body._shells, nestedRegions, body._authoredRadialUses, tolerance: Tolerance);
            }
        return new(body, newId, newRegionId);

        static int SideIndex(BrepFaceUse use) => 2 * use.Face.Index + (use.IsReversed ? 1 : 0);
        static BrepFaceUse Opposite(BrepFaceUse use) => new(use.Face, !use.IsReversed);
    }

    private Brep PutSplitExteriorFirst(CancellationToken cancellationToken)
    {
        var exterior = Array.FindIndex(_regions, region => region.IsExterior);
        if (exterior <= 0)
            return this;
        var regions = (BrepRegion[])_regions.Clone();
        (regions[0], regions[exterior]) = (regions[exterior], regions[0]);
        var shells = (BrepShell[])_shells.Clone();
        RemapShells(new(0));
        RemapShells(new(exterior));
        return new(_vertices, _edges, _loops, _faces, shells, regions, _authoredRadialUses, tolerance: Tolerance);

        void RemapShells(BrepRegionId region)
        {
            foreach (var shell in regions[region.Index].Shells)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var prior = _shells[shell.Index];
                shells[shell.Index] = new(region, prior.Faces.ToArray(), prior.WireEdges.ToArray(), prior.Vertex);
            }
        }
    }

    private bool TryChooseInnerSide(ShellContainmentSearch rays, BrepFaceUse[] sides, int[] boundary,
        CancellationToken cancellationToken, out bool inner)
    {
        foreach (var side in sides)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!TryGetFaceInteriorPoint(side.Face, out var sample) ||
                !GetFace(side.Face).Surface.TryEvaluateNormal(sample.SurfaceParameters.X, sample.SurfaceParameters.Y, out var normal))
                continue;
            var direction = side.IsReversed ? normal.Scale(-1) : normal;
            if (rays.TryReadBoundaryParity(sample.Point, direction, side.Face, boundary, out var forward) &&
                rays.TryReadBoundaryParity(sample.Point, direction.Scale(-1), side.Face, boundary, out var backward) && forward != backward)
            {
                inner = forward;
                return true;
            }
        }
        inner = false;
        return false;
    }

    private bool TryLocateShell(ShellContainmentSearch rays, ReadOnlySpan<BrepFaceUse> faces, ReadOnlySpan<BrepEdgeId> wires,
        BrepVertexId? vertex, int[] boundary, out bool inside, bool nesting = false)
    {
        inside = false;
        if (vertex is { } point)
            return Place(GetVertex(point).Point, out inside);
        foreach (var side in faces)
            if (TryGetFaceInteriorPoint(side.Face, out var face))
            {
                if (Place(face.Point, out inside))
                    return true;
                if (nesting)
                    return false;
            }
        foreach (var wire in wires)
        {
            var edge = GetEdge(wire);
            if (Place(edge.Curve.Evaluate(edge.Interval.Midpoint), out inside))
                return true;
            if (nesting)
                return false;
        }
        return false;

        // Only shell redistribution corresponds to p6.rs::nest_shells. The
        // wire distributors and staged radial pieces keep their own probes.
        bool Place(Point3d origin, out bool located) => nesting
            ? rays.TryReadNestingParity(origin, boundary, out located)
            : TryLocateSplitPoint(rays, origin, boundary, out located);
    }

    private bool TryDistributeSplitWires(ShellContainmentSearch rays, ReadOnlySpan<BrepEdgeId> wires, int[] boundary,
        bool innerIsNew, List<BrepEdgeId> remaining, List<BrepEdgeId> moved, CancellationToken cancellationToken)
    {
        var incident = new Dictionary<BrepVertexId, List<BrepEdgeId>>();
        foreach (var wire in wires)
        {
            var edge = GetEdge(wire);
            Add(edge.StartVertex, wire);
            Add(edge.EndVertex, wire);
        }
        var visited = new HashSet<BrepEdgeId>();
        foreach (var wire in wires)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!visited.Add(wire))
                continue;
            var component = new List<BrepEdgeId> { wire };
            for (var i = 0; i < component.Count; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var edge = GetEdge(component[i]);
                Expand(edge.StartVertex);
                Expand(edge.EndVertex);
            }
            if (!TryLocateShell(rays, [], System.Runtime.InteropServices.CollectionsMarshal.AsSpan(component), null, boundary, out var inside))
                return false;
            (inside == innerIsNew ? moved : remaining).AddRange(component);

            void Expand(BrepVertexId? vertex)
            {
                if (vertex is { } id)
                    foreach (var neighbor in incident[id])
                        if (visited.Add(neighbor))
                            component.Add(neighbor);
            }
        }
        return true;

        void Add(BrepVertexId? vertex, BrepEdgeId wire)
        {
            if (vertex is not { } id)
                return;
            if (!incident.TryGetValue(id, out var neighbors))
                incident.Add(id, neighbors = []);
            neighbors.Add(wire);
        }
    }

    private static bool TryLocateSplitPoint(ShellContainmentSearch rays, Point3d point, int[] boundary, out bool inside)
    {
        foreach (var direction in SplitRegionRayDirections)
            if (rays.TryReadBoundaryParity(point, direction, null, boundary, out inside))
                return true;
        inside = false;
        return false;
    }
}
