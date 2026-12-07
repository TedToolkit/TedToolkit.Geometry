// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts regularized cavity construction in offset/offset_executive/consumed.rs, clip.rs, and isolated.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    private const double RibAngularRoundoff = 64 * 1.1102230246251565e-16;

    private Brep? TryShellConsumedRoundedRibs(bool[] open, ReadOnlySpan<BrepFaceId> openings, double wall, double tolerance,
        CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (!_edges.Any(static edge => !IsAffineBooleanEdge(edge.Curve)))
            return null;
        var (origin, resolution) = ReadPlanarCellFrame(wall, tolerance);
        var supports = new PlanarCellSupport[_faces.Length];
        var hasCurvedFace = false;
        for (var i = 0; i < supports.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = _faces[i];
            if (face.Loops.IsEmpty || face.ProceduralBlend is not null || face.ProceduralSweep is not null)
                return null;
            if (ReadRoundPlane(new(i), origin, resolution) is { } plane)
                supports[i] = new(plane.Normal, plane.Level, open[i]);
            else if (open[i])
                return null;
            else
                hasCurvedFace = true;
        }
        return hasCurvedFace ? TryShellConsumedRibs(supports, openings, origin, wall, tolerance, resolution, cancellationToken,
            lineage, allowCurvedProof: true) : null;
    }

    private Brep? TryShellConsumedRibs(PlanarCellSupport[] original, ReadOnlySpan<BrepFaceId> openings,
        Point3d origin, double wall, double tolerance, double resolution, CancellationToken cancellationToken, ShellLineage? lineage,
        bool allowCurvedProof = false)
    {
        if (!HasValidShellOrientation(allowCurvedProof, cancellationToken))
            return null;
        foreach (var opening in openings)
            if (MatchRibSupport(original, original[opening.Index], resolution) != opening.Index)
                return null;

        var stock = this;
        var supports = original;
        var stockOpenings = new BrepFaceId[openings.Length];
        // Each accepted cut removes faces. Reuse the input frame so that support identities
        // and opening levels can be compared through all reconstructed stocks.
        for (var remaining = _faces.Length; remaining > 0; remaining--)
        {
            if (stock.TryCutConsumedRibs(supports, origin, wall, tolerance, resolution, cancellationToken) is not { } smaller)
                return null;
            stock = smaller;
            supports = stock.ReadPlanarFaceSupports(new bool[stock._faces.Length], origin, resolution, cancellationToken);
            for (var i = 0; i < openings.Length; i++)
            {
                var slot = MatchRibSupport(supports, original[openings[i].Index], resolution);
                if (slot < 0)
                    return null;
                stockOpenings[i] = new(slot);
                supports[slot] = supports[slot] with { IsStationary = true };
            }
            if (stock.IsConvexCell(supports, origin, resolution, cancellationToken))
                break;
        }
        if (!stock.IsConvexCell(supports, origin, resolution, cancellationToken))
            return null;

        var groups = new int[supports.Length];
        if (GroupCoincidentSupports(supports, resolution, groups) is not { } planes)
            return null;
        stock.RequireInwardClearance(wall, stockOpenings, cancellationToken);
        List<int> emitted = [];
        var cavity = BrepPrimitives.BuildPlanarCell(planes, origin, -wall, tolerance, resolution, cancellationToken, emitted);
        var prior = ReadShoulderCutOrigins(stock, original, supports, resolution, cancellationToken);
        var inner = ReadCellOrigins(stock, cavity, prior, emitted, groups);
        SetMassAttributes(cavity, inner);
        var firstPortal = -1;
        for (var i = 0; i < openings.Length; i++)
        {
            var portal = emitted.IndexOf(groups[stockOpenings[i].Index]);
            if (portal < 0 || !RibBoundaryStaysOn(openings[i], cavity, new(portal), tolerance, cancellationToken))
                return null;
            if (i == 0)
                firstPortal = portal;
        }
        if (openings.Length <= 1)
            return AssembleSinglePortalShell(cavity, openings.IsEmpty ? -1 : openings[0].Index,
                firstPortal, inner, tolerance, resolution, cancellationToken, lineage);

        // Openings can meet at a common edge, so their boundary edits must read
        // one shared Boolean imprint of the original stock and the private cavity.
        lineage?.ReadOpenBranchCells(this, inner);
        var joined = BooleanCore(this, cavity, BrepBooleanOperation.Difference, tolerance, cancellationToken, lineage);
        return MeasureRibShellRoundoff(joined, resolution, cancellationToken);
    }

    private Brep? AssembleSinglePortalShell(Brep cavity, int opening, int portal, SupportOffsetLineage inner,
        double tolerance, double resolution, CancellationToken cancellationToken, ShellLineage? lineage)
    {
        if (opening < 0)
        {
            var exterior = Enumerable.Range(0, _faces.Length).Select(i => ReadOutwardFaceUse(new(i))).ToArray();
            return InstallFootprintCavities(exterior, [(cavity, inner)], tolerance, cancellationToken, lineage);
        }
        if (portal < 0 || BrepStitcher.ImprintPlanarInterface(this, new(opening), cavity, new(portal), cancellationToken,
                trackOrigins: lineage is not null) is not { } imprints)
            return null;
        lineage?.ReadOpenBranchCells(this, inner);
        var shell = AssemblePlanarInterface(imprints.First.Imprint, imprints.First.Removed, imprints.Second.Imprint,
            imprints.Second.Removed, subtract: true, keepPlanarSeams: true, tolerance, cancellationToken, lineage);
        return shell is null ? null : MeasureRibShellRoundoff(shell, resolution, cancellationToken);
    }

    private static Brep MeasureRibShellRoundoff(Brep result, double resolution, CancellationToken cancellationToken)
    {
        var (adjusted, gaps) = result.UpdateTolerances(cancellationToken);
        return Math.Max(gaps.MaximumVertexFaceGap, Math.Max(gaps.MaximumVertexEdgeGap, gaps.MaximumEdgeFaceGap)) <= resolution
            ? adjusted : result;
    }

    private SupportOffsetLineage ReadShoulderCutOrigins(Brep stock, PlanarCellSupport[] original,
        PlanarCellSupport[] supports, double resolution, CancellationToken cancellationToken)
    {
        var faces = Array.ConvertAll(supports, support => MatchRibSupport(original, support, resolution));
        var sourceEdges = new Dictionary<(int, int), List<int>>();
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sides = GetRadialEdgeUses(new(i));
            if (sides.Length != 2)
                continue;
            var key = OrderedFaces(sides[0].Face.Index, sides[1].Face.Index);
            if (!sourceEdges.TryGetValue(key, out var previous))
                sourceEdges.Add(key, previous = []);
            previous.Add(i);
        }
        var edges = new int[stock._edges.Length][];
        for (var i = 0; i < edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var sides = stock.GetRadialEdgeUses(new(i));
            var edge = stock._edges[i];
            var a = stock.GetVertex(edge.StartVertex!.Value).Point;
            var b = stock.GetVertex(edge.EndVertex!.Value).Point;
            edges[i] = sides.Length == 2 && sourceEdges.TryGetValue(OrderedFaces(faces[sides[0].Face.Index],
                faces[sides[1].Face.Index]), out var matches) ? matches.Where(Overlaps).ToArray() : [];

            bool Overlaps(int source)
            {
                var old = _edges[source];
                var along = b.OffsetFrom(a);
                if (old.StartVertex is not { } start || old.EndVertex is not { } end || !along.TryNormalizeDirection(out var axis))
                    return false;
                var p = GetVertex(start).Point.OffsetFrom(a).Dot(axis);
                var q = GetVertex(end).Point.OffsetFrom(a).Dot(axis);
                return Math.Min(Math.Max(p, q), along.Length) - Math.Max(Math.Min(p, q), 0) > resolution;
            }
        }
        return new(Array.ConvertAll(faces, face => face < 0 ? [] : new[] { face }), edges);

        static (int, int) OrderedFaces(int first, int second) => (Math.Min(first, second), Math.Max(first, second));
    }

    private bool RibBoundaryStaysOn(BrepFaceId original, Brep made, BrepFaceId face, double tolerance,
        CancellationToken cancellationToken)
    {
        foreach (var id in made.GetFaceEdgeIds(face))
        {
            var edge = made.GetEdge(id);
            if (!IsCurveOnFace(original, edge.Curve, edge.Interval, tolerance, cancellationToken))
                return false;
        }
        return true;
    }

    private static int MatchRibSupport(PlanarCellSupport[] supports, PlanarCellSupport support, double resolution)
    {
        var index = -1;
        for (var i = 0; i < supports.Length; i++)
        {
            if (!support.IsCoincidentWith(supports[i], resolution))
                continue;
            if (index >= 0)
                return -1;
            index = i;
        }
        return index;
    }
}
