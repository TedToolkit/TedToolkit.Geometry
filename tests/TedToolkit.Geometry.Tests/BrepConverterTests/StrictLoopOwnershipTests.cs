// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the face-owned loop representations in topology/brep/validation/assert_valid/base.rs
// and solidcore-record/src/brep/topology.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class StrictLoopOwnershipTests
{
    /// <summary>Rejects an unused loop referencing live edges and keeps its canonical compaction available.</summary>
    [Test]
    public async Task Should_refuse_an_unowned_loop_even_when_its_edges_have_owners()
    {
        var sheet = MakeCompactSheet();
        var index = sheet.Loops.Length;
        var orphan = sheet with { Loops = sheet.Loops.Add(sheet.Loops[0]) };
        var message = $"Loop {index} has no topological owner.";
        await CheckStrictRefusal(orphan, message);
        await CheckPermissive(orphan, BrepTopologyEntity.Loop, index);

        var compact = orphan.CreateCanonicalPart().Record;
        await Assert.That(compact.Loops.Length).IsEqualTo(sheet.Loops.Length);
        compact.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(compact, validateTopology: true).CheckTopology()).IsEmpty();
    }

    /// <summary>Allows distinct loop rows with the same trims but refuses one loop table row used by two faces.</summary>
    [Test]
    public async Task Should_refuse_two_faces_referring_to_the_same_loop()
    {
        var sheet = MakeCompactSheet();
        var second = sheet.Faces[0];
        var distinct = sheet with
        {
            Faces = sheet.Faces.Add(second with { Loops = [1] }),
            Loops = sheet.Loops.Add(sheet.Loops[0]),
            Shells = [new([new(0, false)], []), new([new(1, false)], [])],
            Regions = [new(true, false, [new(0, false), new(1, false)])],
        };
        distinct.ValidateTopology(requireMatchingTrimParameters: true);
        var control = BrepConverter.ToKernel(distinct, validateTopology: true);
        await Assert.That(control.CheckTopology()).IsEmpty();

        var shared = distinct with { Faces = distinct.Faces.SetItem(1, second), Loops = sheet.Loops };
        const string message = "Loop 0 is referenced by more than one face boundary entry.";
        await CheckStrictRefusal(shared, message);
        await CheckPermissive(shared, BrepTopologyEntity.Loop, 0);
        await Assert.That(() => shared.CreateCanonicalPart()).Throws<ArgumentException>().WithMessageMatching(message);
    }

    /// <summary>Keeps an inferred opposite side during permissive import despite an unused edge or vertex.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_permissive_open_sheet_sides_with_other_unowned_entries(bool unusedEdge)
    {
        var sheet = MakeCompactSheet();
        if (unusedEdge)
        {
            var edge = new EdgeRecord(new SegmentRecord(sheet.Vertices[0].Point, sheet.Vertices[2].Point), 0, 1, 0, 2, false, null);
            await CheckPermissive(sheet with { Edges = sheet.Edges.Add(edge) }, BrepTopologyEntity.Edge, sheet.Edges.Length);
        }
        else
        {
            var vertex = new VertexRecord(new(9, 9, 9), null);
            await CheckPermissive(sheet with { Vertices = sheet.Vertices.Add(vertex) }, BrepTopologyEntity.Vertex, sheet.Vertices.Length);
        }
    }

    private static BrepRecord MakeCompactSheet()
    {
        var sheet = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        return sheet with { Shells = [new([new(0, false)], [])], Regions = [new(true, false, [new(0, false)])] };
    }

    private static async Task CheckStrictRefusal(BrepRecord source, string message)
    {
        await Assert.That(() => source.ValidateTopology()).Throws<ArgumentException>().WithMessageMatching(message);
        await Assert.That(() => source.ValidateTopology(requireMatchingTrimParameters: true))
            .Throws<ArgumentException>().WithMessageMatching(message);
        await Assert.That(() => BrepConverter.ToKernel(source, validateTopology: true))
            .Throws<ArgumentException>().WithMessageMatching(message);
    }

    private static async Task CheckPermissive(BrepRecord source, BrepTopologyEntity entity, int index)
    {
        source.ValidateStructure();
        var body = BrepConverter.ToKernel(source, validateTopology: false);
        for (var shell = 0; shell < body.Shells.Length; shell++)
        {
            var faces = body.GetShell(new(shell)).Faces.ToArray();
            await Assert.That(faces.Length).IsEqualTo(2);
            await Assert.That(faces[0].Face).IsEqualTo(faces[1].Face);
            await Assert.That(faces[0].IsReversed != faces[1].IsReversed).IsTrue();
        }
        await Assert.That(body.CheckTopology().Single()).IsEqualTo(new BrepTopologyIssue(BrepTopologyIssueKind.InvalidOwnership, entity, index));
    }
}
