// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the under_an_opening, floor_is_cavity, and wall continuation paths in crossing_loops.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryShellOpenPlanarBranch(BrepFaceId opening, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (!_faces.Any(face => face.Loops.Length > 1) || _faces.Any(face => ReadJoinPlane(face) is null))
            return null;
        var (origin, resolution) = ReadPlanarCellFrame(wall, tolerance);
        if (ReadFootprintStock(origin, resolution, tolerance, trackOrigins: true, cancellationToken) is not { } footprint ||
            footprint.Branches.Count != 1)
            return null;
        var (stock, branches, _, stockOrigins) = footprint;
        var detached = branches[0];
        var branch = detached.Body;
        var attached = detached.Attachment;
        var opened = Array.FindIndex(detached.Origins!.Faces!, origins => origins.Contains(opening.Index));
        if (opened < 0 || opened == branch._faces.Length - 1 || !Array.TrueForAll(_edges, edge => IsAffineBooleanEdge(edge.Curve)))
            return null;

        var stationary = new bool[branch._faces.Length];
        stationary[opened] = true;
        var branchPlanes = branch.ReadPlanarFaceSupports(stationary, origin, resolution, cancellationToken);
        var basePlanes = stock.ReadPlanarFaceSupports(new bool[stock._faces.Length], origin, resolution, cancellationToken);
        if (!stock.IsConvexCell(basePlanes, origin, resolution, cancellationToken) ||
            !branch.IsConvexCell(branchPlanes, origin, resolution, cancellationToken))
            return null;
        stock.RequireInwardClearance(wall, [], cancellationToken);
        var openNormal = branchPlanes[opened].Normal;
        var alignment = openNormal.Dot(attached.Normal);
        const double parallel = 1e-12;
        var opensOnSide = Math.Abs(alignment) <= parallel;
        if (!opensOnSide && alignment < 1 - parallel)
            return null;

        // Join the lower boundary of the branch inset to the base's inset roof.
        branchPlanes[^1] = new(attached.Normal.Scale(-1), wall - attached.Level, true);
        List<int> emittedBranch = [];
        var branchCell = BrepPrimitives.BuildPlanarCell(branchPlanes, origin, -wall, tolerance, resolution, cancellationToken, emittedBranch);
        var continuations = new List<int>();
        for (var i = 0; i < basePlanes.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var plane = basePlanes[i];
            if (plane.IsCoincidentWith(attached, resolution) || !Reaches(plane, plane.Level - wall))
                continue;
            if (opensOnSide && openNormal.Dot(plane.Normal) >= 1 - parallel)
            {
                // Material on the original base side remains below the opening. The branch's
                // bottom face supplies the cavity floor across the exposed part of this strip.
                if (Reaches(plane, plane.Level))
                    throw new NotSupportedException("The cavity beneath the opening reaches past the original base wall.");
                continue;
            }
            if (Math.Abs(plane.Normal.Dot(attached.Normal)) > parallel)
                throw new NotSupportedException("The branch cavity reaches an inclined base wall.");
            // Along a kept wall the shifted base support continues into the branch. Clipping
            // the branch there removes the reversed strip inside the wall above the inset roof.
            continuations.Add(i);
        }

        if (continuations.Count > 0)
        {
            var constraints = branchPlanes.Concat(continuations.Select(i => basePlanes[i])).ToArray();
            emittedBranch.Clear();
            branchCell = BrepPrimitives.BuildPlanarCell(constraints, origin, -wall, tolerance, resolution, cancellationToken, emittedBranch);
        }
        var branchCellOrigins = ReadCellOrigins(branch, branchCell, detached.Origins, emittedBranch);
        // Added supports bound newly generated continuation faces. ReadCellOrigins leaves
        // these faces without a source, just as the native extension does.
        SetMassAttributes(branchCell, branchCellOrigins);

        var baseGroups = new int[basePlanes.Length];
        var baseConstraints = GroupCoincidentSupports(basePlanes, resolution, baseGroups)!;
        List<int> emittedBase = [];
        var baseCell = BrepPrimitives.BuildPlanarCell(baseConstraints, origin, -wall, tolerance, resolution, cancellationToken, emittedBase);
        var baseCellOrigins = ReadCellOrigins(stock, baseCell, stockOrigins!, emittedBase, baseGroups);
        SetMassAttributes(baseCell, baseCellOrigins);
        var roofSupport = Array.FindIndex(basePlanes, plane => plane.IsCoincidentWith(attached, resolution));
        var baseRoof = roofSupport < 0 ? -1 : emittedBase.IndexOf(baseGroups[roofSupport]);
        var branchFloor = emittedBranch.IndexOf(branchPlanes.Length - 1);
        if (baseRoof < 0 || branchFloor < 0 || BrepStitcher.ImprintPlanarInterface(baseCell, new(baseRoof), branchCell,
                new(branchFloor), cancellationToken, trackOrigins: true) is not { } junction)
            return null;
        var union = new ShellLineage(outerOffset: false, baseCellOrigins, branchCellOrigins);
        if (AssemblePlanarInterface(junction.First.Imprint, junction.First.Removed, junction.Second.Imprint,
                junction.Second.Removed, subtract: false, keepPlanarSeams: continuations.Count > 0, tolerance,
                cancellationToken, union) is not { } cavity)
            return null;
        if (cavity.GetMaterialCensus() != (1, 0))
            throw new InvalidOperationException("The cavity beneath the opening does not connect to the branch.");

        var mergedOrigins = union.Faces!;
        var portal = Array.FindIndex(mergedOrigins, origins => origins.Contains((true, opening.Index)));
        if (portal < 0 || BrepStitcher.ImprintPlanarInterface(this, opening, cavity, new(portal), cancellationToken,
                trackOrigins: lineage is not null) is not { } imprints)
            return null;
        lineage?.ReadOpenBranchCells(this, new(Array.ConvertAll(mergedOrigins, origins => origins.Select(x => x.Source).Distinct().ToArray()),
            union.Edges!));
        var result = AssemblePlanarInterface(imprints.First.Imprint, imprints.First.Removed, imprints.Second.Imprint,
            imprints.Second.Removed, subtract: true, keepPlanarSeams: true, tolerance, cancellationToken, lineage);
        if (result is null)
            return null;

        // Two planar imprints independently evaluate shared endpoints. Record their rounding
        // error on the entities, within the resolution already used to intersect the cells.
        var (adjusted, gaps) = result.UpdateTolerances(cancellationToken);
        return gaps.MaximumVertexEdgeGap <= resolution && gaps.MaximumVertexFaceGap <= resolution &&
            gaps.MaximumEdgeFaceGap <= resolution ? adjusted : result;

        bool Reaches(PlanarCellSupport plane, double level) => Array.Exists(branchCell._vertices,
            vertex => plane.Normal.Dot(vertex.Point.OffsetFrom(origin)) > level + resolution);
    }

    private static SupportOffsetLineage ReadCellOrigins(Brep stock, Brep result, SupportOffsetLineage original,
        List<int> emitted, int[]? groups = null)
    {
        var local = new SupportOffsetLineage();
        local.ReadPlanar(stock, result, groups ?? Enumerable.Range(0, stock._faces.Length).ToArray(), emitted);
        return local.From(original);
    }

    private void SetMassAttributes(Brep cell, SupportOffsetLineage origins)
    {
        for (var i = 0; i < cell._faces.Length; i++)
        {
            var ids = origins.Faces![i];
            if (ids.Length > 0 && GetFace(new(ids[0])).MassAttribute is { } mass &&
                ids.All(id => GetFace(new(id)).MassAttribute == mass))
                cell._faces[i] = cell._faces[i].WithMassAttribute(mass);
        }
    }
}
