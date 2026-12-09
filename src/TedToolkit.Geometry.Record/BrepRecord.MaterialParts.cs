// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-record/src/brep/part.rs::{part,renumbered,compound}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>Represents a B-rep part and its correspondence to the source topology.</summary>
/// <param name="Record">The extracted or combined record.</param>
/// <param name="SourceFaces">The source index of each face in result order.</param>
/// <param name="SourceEdges">The source index of each edge in result order.</param>
/// <param name="SourceVertices">The source index of each vertex in result order.</param>
public sealed record BrepRecordPart(BrepRecord Record, ImmutableArray<int> SourceFaces, ImmutableArray<int> SourceEdges,
    ImmutableArray<int> SourceVertices);

public sealed partial record BrepRecord
{
    /// <summary>Copies the selected bounded material regions into a compact B-rep.</summary>
    /// <param name="regionIndices">Distinct region table indices in the order the part should list them.</param>
    /// <returns>The part and the corresponding source topology indices.</returns>
    /// <remarks>Retains the selected regions' shells and the voids they bound. A selected island remains in its void
    /// when that void is retained. Otherwise the exterior surrounds it. Faces and edges shared by retained shells
    /// keep their identity. Retained radial cycles start at the canonical primary use. Missing or stale lists
    /// are rebuilt from the retained face loops. An empty selection produces the empty B-rep.</remarks>
    /// <exception cref="ArgumentNullException">The selection is null.</exception>
    /// <exception cref="ArgumentException">The record or selection has invalid material topology.</exception>
    public BrepRecordPart ExtractMaterialRegions(IEnumerable<int> regionIndices)
    {
        ArgumentNullException.ThrowIfNull(regionIndices);
        ValidateStructure(allowVertexOnlyFaces: false, validateRadialUses: false);
        return ExtractMaterialPart(regionIndices, rebuildRadialUses: true);
    }

    private BrepRecordPart ExtractMaterialPart(IEnumerable<int> regionIndices, bool rebuildRadialUses = false)
    {
        var enclosedByShell = new int?[Shells.Length];
        var aroundShell = new int?[Shells.Length];
        for (var regionIndex = 0; regionIndex < Regions.Length; regionIndex++)
        {
            var region = Regions[regionIndex];
            for (var position = 0; position < region.Shells.Length; position++)
            {
                var shell = region.Shells[position].Shell;
                var ownership = position == 0 && !region.IsExterior ? enclosedByShell : aroundShell;
                Require(!ownership[shell].HasValue, "The shell has conflicting region ownership.");
                ownership[shell] = regionIndex;
            }
        }

        var regions = new List<RegionRecord>();
        var selected = new HashSet<int>();
        var voids = new Dictionary<int, List<ShellUseRecord>>();
        var voidOrder = new List<int>();
        foreach (var index in regionIndices)
        {
            CheckIndex(index, Regions.Length);
            Require(selected.Add(index), "A material region was selected more than once.");
            var region = Regions[index];
            Require(!region.IsExterior && !region.IsVoid && !region.Shells.IsEmpty,
                "A material part requires bounded material regions with an outer shell.");
            regions.Add(region);
            foreach (var use in region.Shells.Skip(1))
                if (enclosedByShell[use.Shell] is int cavity)
                {
                    Require(Regions[cavity].IsVoid, "A closed inner shell of a material region must enclose a void.");
                    voids.Add(cavity, [Regions[cavity].Shells[0]]);
                    voidOrder.Add(cavity);
                }
        }

        var exterior = ImmutableArray.CreateBuilder<ShellUseRecord>();
        foreach (var region in regions)
        {
            var outer = region.Shells[0];
            var surrounding = outer with { IsReversed = !outer.IsReversed };
            if (aroundShell[outer.Shell] is int parent && voids.TryGetValue(parent, out var cavity))
                cavity.Add(surrounding);
            else
                exterior.Add(surrounding);
        }

        RegionRecord[] retained =
        [
            new(true, false, exterior.ToImmutable()),
            .. regions,
            .. voidOrder.Select(cavity => new RegionRecord(false, true, [.. voids[cavity]])),
        ];
        var part = RenumberTopology(retained, includeUnreferenced: false, includeRadialUses: !rebuildRadialUses);
        var record = rebuildRadialUses ? part.Record.WithCanonicalRadialUses(this, part.Faces, part.Edges) : part.Record;
        record.ValidateTopology();
        return new(record, [.. part.Faces], [.. part.Edges], [.. part.Vertices]);
    }

    /// <summary>Copies the material regions of independent B-rep records into one record.</summary>
    /// <param name="records">Source records in the order their material regions should appear.</param>
    /// <returns>The material compound and the source topology indices.</returns>
    /// <remarks>
    /// Source indices address each input topology table concatenated in input order.
    /// Each body keeps separate topology at coincident positions. The compound uses the greatest authored tolerance.
    /// Open and lower-dimensional shells carried by material regions are included. Inputs with no material
    /// contribute their authored tolerance, and a compound with no material is the empty B-rep.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The sequence is null.</exception>
    /// <exception cref="ArgumentException">An input record or its material topology is invalid.</exception>
    public static BrepRecordPart CreateMaterialCompound(IEnumerable<BrepRecord> records)
    {
        ArgumentNullException.ThrowIfNull(records);
        var vertices = ImmutableArray.CreateBuilder<VertexRecord>();
        var edges = ImmutableArray.CreateBuilder<EdgeRecord>();
        var loops = ImmutableArray.CreateBuilder<LoopRecord>();
        var faces = ImmutableArray.CreateBuilder<FaceRecord>();
        var shells = ImmutableArray.CreateBuilder<ShellRecord>();
        var regions = ImmutableArray.CreateBuilder<RegionRecord>();
        var exterior = ImmutableArray.CreateBuilder<ShellUseRecord>();
        double? tolerance = null;
        regions.Add(new(true, false, []));

        foreach (var record in records)
        {
            Require(record is not null, "A compound source record is missing.");
            record.ValidateStructure();
            Require(record.Regions.Any(region => region.IsExterior), "A compound source requires an exterior region.");
            var (v0, e0, l0, f0, s0) = (vertices.Count, edges.Count, loops.Count, faces.Count, shells.Count);
            int Vertex(int index) => checked(index + v0);
            int Edge(int index) => checked(index + e0);
            int Loop(int index) => checked(index + l0);
            int Face(int index) => checked(index + f0);
            int Shell(int index) => checked(index + s0);

            foreach (var region in record.Regions)
            {
                var remapped = RemapRegion(region, Shell);
                if (region.IsExterior)
                    exterior.AddRange(remapped.Shells);
                else
                    regions.Add(remapped);
            }
            vertices.AddRange(record.Vertices);
            edges.AddRange(record.Edges.Select(edge => RemapEdge(edge, Vertex, Face)));
            loops.AddRange(record.Loops.Select(loop => RemapLoop(loop, Vertex, Edge)));
            faces.AddRange(record.Faces.Select(face => RemapFace(face, Loop)));
            shells.AddRange(record.Shells.Select(shell => RemapShell(shell, Vertex, Face, Edge)));
            if (record.Tolerance is double authored && (tolerance is null || authored > tolerance))
                tolerance = authored;
        }

        regions[0] = regions[0] with { Shells = exterior.ToImmutable() };
        var combined = new BrepRecord(CurrentVersion, vertices.ToImmutable(), edges.ToImmutable(), loops.ToImmutable(),
            faces.ToImmutable(), shells.ToImmutable(), regions.ToImmutable()) { Tolerance = tolerance };
        // The extraction reanchors surviving radial cycles in the final order.
        return combined.ExtractMaterialPart(combined.GetMaterialRegionIndices());
    }
}
