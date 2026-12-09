// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Follows solidcore-record/src/brep/part.rs::part_uses using the historical shared-edge capture.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class MaterialPartRadialFallbackTests
{
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_recover_absent_or_stale_radial_metadata_from_retained_face_loops(bool stale, bool both)
    {
        var (source, shared) = await ReadSharedEdge();
        var edge = source.Edges[shared];
        var native = edge.Uses!.Value;
        var supplied = source with
        {
            Edges = source.Edges.SetItem(shared, edge with
            {
                Uses = stale ? native.SetItem(1, native[1] with { IsUpper = !native[1].IsUpper }) : null,
            }),
        };
        var before = JsonSerializer.Serialize(supplied);
        if (stale)
        {
            await Assert.That(() => supplied.ValidateStructure()).Throws<ArgumentException>();
            await Assert.That(() => BrepConverter.ValidateRecord(supplied)).Throws<ArgumentException>();
        }
        else
        {
            supplied.ValidateTopology(requireMatchingTrimParameters: true);
        }

        int[] regions = both ? [1, 2] : [1];
        var clean = source.ExtractMaterialRegions(regions);
        var recovered = supplied.ExtractMaterialRegions(regions);
        BrepConverter.ValidateRecord(recovered.Record);
        await Assert.That(JsonSerializer.Serialize(recovered)).IsEqualTo(JsonSerializer.Serialize(clean));
        var resultIndex = recovered.SourceEdges.IndexOf(shared);
        var retained = recovered.Record.Edges[resultIndex];
        var expectedCount = both ? 4 : 2;
        await Assert.That(retained.Uses?.Length).IsEqualTo((int?)expectedCount);
        await Assert.That((retained.Start, retained.End, retained.Tolerance)).IsEqualTo((edge.Start, edge.End, edge.Tolerance));
        var kernel = BrepConverter.ToKernel(recovered.Record, validateTopology: true);
        await Assert.That(kernel.GetRadialEdgeUses(new(resultIndex)).Length).IsEqualTo(expectedCount);
        await Assert.That(kernel.GetVolume(1e-8)).IsEqualTo(both ? 16d : 8d).Within(1e-8);
        if (both)
            await Assert.That(recovered.Record.GetMaterialRegionContacts().Single().Kind).IsEqualTo(MaterialContactKind.Edge);
        else
            await Assert.That(kernel.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(JsonSerializer.Serialize(supplied)).IsEqualTo(before);
    }

    [Test]
    public async Task Should_keep_and_reanchor_a_complete_authored_cycle_instead_of_replacing_its_order()
    {
        var (source, shared) = await ReadSharedEdge();
        var edge = source.Edges[shared];
        var cycle = edge.Uses!.Value;
        var ordered = cycle.SetItem(1, cycle[2]).SetItem(2, cycle[1]);
        var authored = source with { Edges = source.Edges.SetItem(shared, edge with { Uses = ordered }) };
        authored.ValidateTopology(requireMatchingTrimParameters: true);

        var extracted = authored.ExtractMaterialRegions([2, 1]);
        extracted.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var index = extracted.SourceEdges.IndexOf(shared);
        var actual = extracted.Record.Edges[index].Uses!.Value;
        var walk = source.ExtractMaterialRegions([2, 1]);
        var walkedCycle = walk.Record.Edges[walk.SourceEdges.IndexOf(shared)].Uses!.Value;
        var mapped = ordered.Select(use => use with { Face = extracted.SourceFaces.IndexOf(use.Face) }).ToArray();
        var start = Array.IndexOf(mapped, walkedCycle[0]);
        await Assert.That(start).IsGreaterThan(0);
        await Assert.That(actual.SequenceEqual(mapped.Skip(start).Concat(mapped.Take(start)))).IsTrue();
        await Assert.That(actual.SequenceEqual(walkedCycle)).IsFalse();

        var single = authored.ExtractMaterialRegions([2]);
        single.Record.ValidateTopology(requireMatchingTrimParameters: true);
        var surviving = ordered.Where(use => single.SourceFaces.Contains(use.Face))
            .Select(use => use with { Face = single.SourceFaces.IndexOf(use.Face) }).ToArray();
        var retained = single.Record.Edges[single.SourceEdges.IndexOf(shared)].Uses!.Value;
        await Assert.That(surviving.Length).IsEqualTo(2);
        await Assert.That(retained.ToHashSet().SetEquals(surviving)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_a_disconnected_face_loop_even_with_an_omitted_radial_list()
    {
        var (source, shared) = await ReadSharedEdge();
        var edge = source.Edges[shared];
        var occurrence = edge.Uses!.Value[0];
        var loopId = source.Faces[occurrence.Face].Loops[occurrence.LoopIndex];
        var loop = source.Loops[loopId];
        var trim = loop.Trims[occurrence.TrimIndex];
        var malformed = source with
        {
            Edges = source.Edges.SetItem(shared, edge with { Uses = null }),
            Loops = source.Loops.SetItem(loopId, loop with
            {
                Trims = loop.Trims.SetItem(occurrence.TrimIndex, trim with { IsReversed = !trim.IsReversed }),
            }),
        };
        malformed.ValidateStructure();
        var error = await Assert.That(() => malformed.ExtractMaterialRegions([1, 2])).Throws<ArgumentException>();
        await Assert.That(error?.Message).IsEqualTo("Successive loop trims must share an endpoint.");
    }

    private static async Task<(BrepRecord Body, int Edge)> ReadSharedEdge()
    {
        var (raw, _) = await SolidCoreReference.ReadRecord("record_queries", "TEDTOOLKIT_RECORD_QUERIES_REFERENCE", "edge-body");
        var source = BrepConverter.FromSolidCoreRecord(raw);
        source.ValidateTopology(requireMatchingTrimParameters: true);
        return (source, Enumerable.Range(0, source.Edges.Length).Single(i => source.Edges[i].Uses is { Length: 4 }));
    }
}
