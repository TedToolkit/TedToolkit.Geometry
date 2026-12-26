// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts gather and stitch_with in solidcore-ops/src/stitch.rs, and
// cover_widest_tolerance in solidcore-kernel/src/topology/brep/p2.rs.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    /// <summary>Assembles distinct snapshots in input order while keeping their topology separate.</summary>
    /// <param name="sources">The source snapshots. Repeated references are included once.</param>
    /// <remarks>When all body tolerances are positive, the assembly uses the smallest one.
    /// The tolerances of individual faces, edges and vertices are unchanged.</remarks>
    /// <exception cref="ArgumentException">The sources contain no faces.</exception>
    public static Brep Gather(ReadOnlySpan<Brep> sources)
    {
        var distinct = new HashSet<Brep>(ReferenceEqualityComparer.Instance);
        var ordered = new List<Brep>(sources.Length);
        var tightest = double.PositiveInfinity;
        foreach (var source in sources)
        {
            ArgumentNullException.ThrowIfNull(source);
            if (distinct.Add(source))
            {
                ordered.Add(source);
                tightest = Math.Min(tightest, source.Tolerance);
            }
        }
        var body = Compose(ordered.ToArray(), preserveRadialOrder: true);
        if (body.Faces.IsEmpty)
            throw new ArgumentException("An assembly requires at least one face.", nameof(sources));
        return tightest > 0 && tightest < body.Tolerance ? body.WithTolerance(tightest) : body;
    }

    /// <summary>Sews eligible edges at the supplied distance and orients the result.</summary>
    /// <param name="source">The snapshot to sew.</param>
    /// <param name="tolerance">The finite positive stitch distance in model units.</param>
    /// <returns>The sewn body and whether it closes as a manifold solid.</returns>
    /// <remarks>If an entity tolerance reaches a thousand times the body tolerance, sewing
    /// raises the body tolerance and every smaller entity tolerance to cover the widest one.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">Gluing onto shared edges would open material or leave a new spine.</exception>
    public static (Brep Body, bool IsClosed) StitchAtTolerance(Brep source, double tolerance) =>
        StitchAtToleranceCore(source, tolerance, trackOrigins: false, out _);

    /// <summary>Sews eligible boundaries at an explicitly requested gap limit and orients the result.</summary>
    /// <param name="source">The snapshot to sew.</param>
    /// <param name="tolerance">The finite positive maximum pairing distance in model units.</param>
    /// <returns>The sewn body and whether it closes as a manifold solid.</returns>
    /// <remarks>The stored vertex and edge tolerances describe geometric uncertainty and do not enlarge the
    /// pairing distance. The accepted edits retain their usual tolerance cover and orientation checks.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">Gluing onto shared edges would open material or leave a new spine.</exception>
    public static (Brep Body, bool IsClosed) StitchAtRequestedTolerance(Brep source, double tolerance) =>
        StitchAtToleranceCore(source, tolerance, trackOrigins: false, out _, strictTolerance: true);

    /// <summary>Sews a body and propagates its application attributes through the accepted edits.</summary>
    /// <param name="source">The snapshot with the original face, edge, and vertex values.</param>
    /// <param name="tolerance">The finite positive stitch distance in model units.</param>
    /// <returns>The sewn snapshot and whether it encloses a manifold solid.</returns>
    /// <remarks>The retained piece of a split keeps its value. Each additional piece receives the split rule.
    /// During a join, the removed edge or vertex supplies the merge rule and the survivor supplies its current value.
    /// A discarded sewing trial calls no rules.</remarks>
    public static (BrepProvenance Result, bool IsClosed) StitchWithProvenance(BrepProvenance source, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(source);
        var stages = new List<BrepStitchProvenanceStage>();
        var (body, closed) = StitchAtToleranceCore(source.Body, tolerance, trackOrigins: true, out var lineage, stages);
        return (source.AfterStitch(body, lineage!.Faces, stages), closed);
    }

    internal static (Brep Body, bool IsClosed, int[] Faces, int[][] Edges) StitchWithLineage(Brep source, double tolerance)
    {
        var (body, closed) = StitchAtToleranceCore(source, tolerance, trackOrigins: true, out var lineage);
        return (body, closed, lineage!.Faces, lineage.Edges);
    }

    private static (Brep Body, bool IsClosed) StitchAtToleranceCore(Brep source, double tolerance, bool trackOrigins,
        out StitchLineage? lineage, List<BrepStitchProvenanceStage>? stages = null, bool strictTolerance = false)
    {
        ArgumentNullException.ThrowIfNull(source);
        ValidateOrientationTolerance(tolerance);
        var options = new BrepAdvancedStitchOptions();
        var first = new StitchState(source, solid: false, wellFormed: false, options, fastEdgeCompare: true,
            trackOrigins: trackOrigins, trackProvenance: stages is not null,
            closureTracking: new(1, null, default, CoverJoinedFaces: true), strictTolerance: strictTolerance);
        var sewn = first.RunAdvanced(tolerance);
        lineage = trackOrigins ? new(source.Faces.Length, first.ReadEdgeOrigins()) : null;
        stages?.Add(first.ReadProvenanceStage());
        var body = sewn.Body;
        if (HasOpenEdge(body))
        {
            var second = new StitchState(body, solid: false, wellFormed: false, options with { ManifoldOnly = false },
                fastEdgeCompare: true, closeAtSharedEdges: true, trackOrigins: trackOrigins, trackProvenance: stages is not null,
                closureTracking: new(2, null, default, CoverJoinedFaces: true), strictTolerance: strictTolerance);
            var trial = second.RunAdvanced(tolerance);
            if (trial.StitchedEdgeCount > 0)
                body = CloseOnSharedEdges(body, trial.Body, second.ReadInheritedSpines(), lineage,
                    trackOrigins ? second.ReadEdgeOrigins() : null, stages, stages is null ? null : second.ReadProvenanceStage());
        }

        var open = HasOpenEdge(body);
        body = OrientTrimmedSurfaces(body, unifyOnly: open, modelTolerance: tolerance).Body;
        body = body.CoverWidestStitchTolerance();
        return (body, !open && body.IsManifoldSolid);
    }

    private static bool HasOpenEdge(Brep body)
    {
        for (var i = 0; i < body.Edges.Length; i++)
            if (body.IsLaminaEdge(new(i)))
                return true;
        return false;
    }

    private static Brep CloseOnSharedEdges(Brep before, Brep trial, bool[] inheritedSpines,
        StitchLineage? lineage, int[][]? trialEdges, List<BrepStitchProvenanceStage>? stages, BrepStitchProvenanceStage? trialStage)
    {
        var previousOwners = ReadSideOwners(before);
        var trialOwners = ReadSideOwners(trial);
        for (var i = 0; i < previousOwners.Length; i++)
            if (!before.Regions[previousOwners[i]].IsVoid && trial.Regions[trialOwners[i]].IsVoid)
                throw new NotSupportedException("Gluing the sheet onto shared edges would open a material region.");

        var regionShells = before.Regions.ToArray().Select(region => new StitchRegion(region.IsExterior, region.IsVoid)).ToList();
        var exterior = regionShells.FindIndex(region => region.IsExterior);
        var owners = new int[previousOwners.Length];
        var gainedMaterial = new HashSet<int>();
        foreach (var sides in trial.GroupRadialFaceSides(CancellationToken.None))
        {
            var original = sides.Select(side => previousOwners[GetSideIndex(side.Face.Index, side.IsReversed)]).Distinct().ToArray();
            var owner = original[0];
            if (original.Length > 1 || owner == exterior)
            {
                var material = original.FirstOrDefault(index => !regionShells[index].IsVoid, -1);
                var bounded = trial.GetShellVolumeSign(sides) < 0;
                if (material >= 0 && original.Contains(exterior) && !bounded)
                    throw new NotSupportedException("Gluing the sheet onto shared edges would open a material region.");
                if (material >= 0)
                    owner = material;
                else if (bounded)
                {
                    owner = regionShells.Count;
                    regionShells.Add(new(false, false));
                }
                else if (original.Contains(exterior))
                    owner = exterior;
            }

            foreach (var side in sides)
            {
                var index = GetSideIndex(side.Face.Index, side.IsReversed);
                owners[index] = owner;
                if (regionShells[previousOwners[index]].IsVoid && !regionShells[owner].IsVoid)
                    gainedMaterial.Add(owner);
            }
            regionShells[owner].Shells.Add(new(new(owner), sides));
        }
        if (gainedMaterial.Count == 0)
            return before;

        var internalFaces = new HashSet<BrepFaceId>();
        for (var i = 0; i < trial.Faces.Length; i++)
        {
            var a = 2 * i;
            var b = a + 1;
            if (owners[a] != owners[b] && !regionShells[owners[a]].IsVoid && !regionShells[owners[b]].IsVoid &&
                (previousOwners[a] == previousOwners[b] || regionShells[previousOwners[a]].IsVoid || regionShells[previousOwners[b]].IsVoid))
                internalFaces.Add(new(i));
        }

        for (var i = 0; i < trial.Edges.Length; i++)
        {
            if (inheritedSpines[i])
                continue;
            var count = 0;
            foreach (var use in trial.GetRadialEdgeUses(new(i)))
                if (!internalFaces.Contains(use.Face) && ++count > 2)
                    throw new NotSupportedException("Gluing the sheet onto shared edges would leave a new spine edge.");
        }

        foreach (var shell in trial.Shells)
        {
            if (!shell.Vertex.HasValue && shell.WireEdges.IsEmpty)
                continue;
            // A changed face shell can move into the closed cell. Preserve the original region for other components.
            var owner = !shell.Faces.IsEmpty
                ? owners[GetSideIndex(shell.Faces[0].Face.Index, shell.Faces[0].IsReversed)]
                : shell.Region.Index < before.Regions.Length ? shell.Region.Index : exterior;
            regionShells[owner].Shells.Add(new(new(owner), [], shell.WireEdges.ToArray(), shell.Vertex));
        }
        var shells = new List<BrepShell>();
        var regions = new List<BrepRegion>();
        var closedRegions = new HashSet<BrepRegionId>();
        for (var index = 0; index < regionShells.Count; index++)
        {
            var region = regionShells[index];
            if (!region.IsExterior && region.Shells.Count == 0)
                continue;
            var id = new BrepRegionId(regions.Count);
            var ids = new BrepShellId[region.Shells.Count];
            for (var i = 0; i < ids.Length; i++)
            {
                ids[i] = new(shells.Count);
                var shell = region.Shells[i];
                shells.Add(new(id, shell.Faces.ToArray(), shell.WireEdges.ToArray(), shell.Vertex));
            }
            regions.Add(new(region.IsExterior, ids, region.IsVoid));
            if (gainedMaterial.Contains(index))
                closedRegions.Add(id);
        }
        var body = new Brep(trial.Vertices.ToArray(), trial.Edges.ToArray(), trial.Loops.ToArray(), trial.Faces.ToArray(),
            [.. shells], [.. regions], tolerance: trial.Tolerance).AssignExteriorComponentsIn(closedRegions);
        lineage?.ApplyStitch(trialEdges!);
        stages?.Add(trialStage!);
        if (internalFaces.Count == 0)
            return body;
        if (lineage is null)
            return body.RemoveFaces(internalFaces.ToArray());
        var reduced = body.RemoveFacesWithMaps(internalFaces.ToArray(), out var edgeMap, out var vertexMap, out _);
        lineage.RemoveFaces(internalFaces, edgeMap, reduced.Edges.Length);
        if (stages is not null)
        {
            var kept = new int[reduced.Edges.Length];
            foreach (var (beforeId, after) in edgeMap)
                kept[after.Index] = beforeId.Index;
            var vertexSources = new int[reduced.Vertices.Length];
            foreach (var (beforeId, after) in vertexMap)
                vertexSources[after.Index] = beforeId.Index;
            stages.Add(new([], kept, [], vertexSources));
        }
        return reduced;
    }

    private sealed class StitchLineage(int faceCount, int[][] edges)
    {
        internal int[] Faces { get; private set; } = Enumerable.Range(0, faceCount).ToArray();
        internal int[][] Edges { get; private set; } = edges;

        internal void ApplyStitch(int[][] edgeMap) => Edges = Array.ConvertAll(edgeMap,
            origins => origins.SelectMany(index => Edges[index]).Distinct().Order().ToArray());

        internal void RemoveFaces(HashSet<BrepFaceId> removed, Dictionary<BrepEdgeId, BrepEdgeId> edgeMap, int edgeCount)
        {
            Faces = Faces.Where((_, i) => !removed.Contains(new(i))).ToArray();
            var edges = new int[edgeCount][];
            foreach (var (before, after) in edgeMap)
                edges[after.Index] = Edges[before.Index];
            Edges = edges;
        }
    }

    private static int[] ReadSideOwners(Brep body)
    {
        var owners = new int[2 * body.Faces.Length];
        foreach (var shell in body.Shells)
            foreach (var side in shell.Faces)
                owners[GetSideIndex(side.Face.Index, side.IsReversed)] = shell.Region.Index;
        return owners;
    }

    private static int GetSideIndex(int face, bool reversed) => 2 * face + (reversed ? 1 : 0);

    private sealed record StitchRegion(bool IsExterior, bool IsVoid)
    {
        internal List<BrepShell> Shells { get; } = [];
    }
}
