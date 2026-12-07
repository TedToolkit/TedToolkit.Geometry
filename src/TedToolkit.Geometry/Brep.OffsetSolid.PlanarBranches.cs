// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts offset/offset_executive/extinct_branches.rs and the merged inset sequence in p2.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private Brep? TryInsetPlanarFootprintBranches(double wall, double tolerance, CancellationToken cancellationToken)
    {
        if (!_faces.Any(static face => face.Loops.Length > 1) ||
            _faces.Any(static face => face.SurfaceLabel is not null || face.ProceduralBlend is not null ||
                face.ProceduralSweep is not null) ||
            _edges.Any(static edge => !IsAffineBooleanEdge(edge.Curve)))
            return null;
        var (origin, resolution) = ReadPlanarCellFrame(wall, tolerance);
        if (wall <= resolution || _faces.Any(face => ReadAxialCapPlane(face, resolution, allowCapRoundoff: true) is null))
            return null;
        if (ReadFootprintStock(origin, resolution, tolerance, trackOrigins: true, cancellationToken) is not { } footprint ||
            footprint.Branches.Count == 0)
            return null;

        var (stock, branches, _, _) = footprint;
        var supports = stock.ReadPlanarFaceSupports(new bool[stock._faces.Length], origin, resolution, cancellationToken);
        if (!stock.IsConvexCell(supports, origin, resolution, cancellationToken))
            return null;
        var inset = stock.BuildConvexPlanarOffset(supports, origin, -wall, tolerance, resolution, cancellationToken);
        var cells = new List<Brep> { inset };
        foreach (var branch in branches)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var support = Array.FindIndex(supports, plane => plane.IsCoincidentWith(branch.Attachment, resolution));
            if (support < 0)
                return null;
            // Both sides of the temporary joint use the same support before displacement.
            var attached = branch with { Attachment = supports[support] };
            if (BuildBranchCavity(attached, supports, origin, wall, tolerance, resolution, cancellationToken,
                    rejectUnseparatedWalls: true) is not { } extension)
                continue;
            if (inset.Faces.IsEmpty)
                throw new InvalidOperationException("A surviving branch has no displaced base support.");
            SetMassAttributes(extension.Cell, extension.Origins!);
            cells.Add(extension.Cell);
        }
        if (cells.Count == 1)
            return inset;

        // Each branch's temporary floor lies on the base's displaced roof. Cancel their shared
        // material before sewing so the remaining roof carries exactly the surviving footprints.
        var staged = BrepStitcher.Compose(System.Runtime.InteropServices.CollectionsMarshal.AsSpan(cells));
        var patches = new PlanarOffsetPatch[staged.Faces.Length];
        for (var i = 0; i < patches.Length; i++)
        {
            var face = new BrepFaceId(i);
            patches[i] = new(staged.ReadOutwardFaceUse(face), face);
        }
        var (sheets, _) = staged.CancelOppositePlanarPatches(patches, tolerance, cancellationToken);
        var (result, closed) = BrepStitcher.StitchAtTolerance(sheets, tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        if (!closed)
            throw new InvalidOperationException("The displaced planar branch sheets failed to form a closed body.");

        // Imprinting the roof evaluates the shared trim endpoints in a new chart.
        // Keep the measured rounding error only within the cell construction resolution.
        var (adjusted, gaps) = result.UpdateTolerances(cancellationToken);
        return gaps.MaximumVertexEdgeGap <= resolution && gaps.MaximumVertexFaceGap <= resolution &&
            gaps.MaximumEdgeFaceGap <= resolution ? adjusted : result;
    }
}
