// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the complete edge/vertex walks in solidcore-record/src/brep/topology.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class RecordTopologyOwnershipTests
{
    /// <summary>Refuses an orphan vertex during strict portable validation and leaves it available to permissive import.</summary>
    [Test]
    public async Task Should_refuse_an_orphan_vertex_only_during_strict_validation()
    {
        var sheet = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        sheet.ValidateTopology(requireMatchingTrimParameters: true);
        var vertex = sheet.Vertices.Length;
        var orphan = sheet with { Vertices = sheet.Vertices.Add(new(new(9, 9, 9), null) { Tolerance = 1e-7 }) };

        orphan.ValidateStructure();
        var permissive = BrepConverter.ToKernel(orphan, validateTopology: false);
        await Assert.That(permissive.GetVertex(new(vertex)).Point).IsEqualTo(new Point3d(9, 9, 9));
        await Assert.That(permissive.CheckTopology().Single()).IsEqualTo(
            new BrepTopologyIssue(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Vertex, vertex));

        var message = $"Vertex {vertex} has no topological owner.";
        await Assert.That(() => orphan.ValidateTopology()).Throws<ArgumentException>().WithMessageMatching(message);
        await Assert.That(() => orphan.ValidateTopology(requireMatchingTrimParameters: true))
            .Throws<ArgumentException>().WithMessageMatching(message);
        await Assert.That(() => BrepConverter.ToKernel(orphan, validateTopology: true))
            .Throws<ArgumentException>().WithMessageMatching(message);
    }

    /// <summary>Requires an edge owner even when its endpoints and radial data are valid.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refuse_an_orphan_edge_only_during_strict_validation(bool explicitRadialUses)
    {
        var sheet = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var id = sheet.Edges.Length;
        var diagonal = new EdgeRecord(new SegmentRecord(sheet.Vertices[0].Point, sheet.Vertices[2].Point), 0, 1, 0, 2, false, null)
        {
            Uses = explicitRadialUses ? ImmutableArray<EdgeUseReferenceRecord>.Empty : null,
        };
        var orphan = sheet with { Edges = sheet.Edges.Add(diagonal) };
        orphan.ValidateStructure();

        var permissive = BrepConverter.ToKernel(orphan, validateTopology: false);
        var edge = permissive.GetEdge(new(id));
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(0, 1));
        await Assert.That(edge.StartVertex?.Index).IsEqualTo(0);
        await Assert.That(edge.EndVertex?.Index).IsEqualTo(2);
        await Assert.That(permissive.CheckTopology().Single()).IsEqualTo(
            new BrepTopologyIssue(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Edge, id));

        var message = $"Edge {id} has no topological owner.";
        await Assert.That(() => orphan.ValidateTopology()).Throws<ArgumentException>().WithMessageMatching(message);
        await Assert.That(() => orphan.ValidateTopology(requireMatchingTrimParameters: true))
            .Throws<ArgumentException>().WithMessageMatching(message);
        await Assert.That(() => BrepConverter.ToKernel(orphan, validateTopology: true))
            .Throws<ArgumentException>().WithMessageMatching(message);
    }
}
