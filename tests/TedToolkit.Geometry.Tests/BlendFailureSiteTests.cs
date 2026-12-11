// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises error.rs::Site::or and caller-body mapping at a genuine topology refusal.

namespace TedToolkit.Geometry.Tests;

internal sealed class BlendFailureSiteTests
{
    [Test]
    public async Task A_squeeze_refusal_names_only_the_callers_topology_even_when_every_body_uses_the_same_slots()
    {
        var target = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);
        var other = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 0, 0)), 2, 3, 4);
        var insertion = new BrepBlendInsertion(new(), target, target, other);
        foreach (var role in Enum.GetValues<BrepInsertionBody>())
        {
            var edge = insertion.BindEdge(role, new(0));
            var actual = edge.Body.GetEdge(edge.Id);
            var unrelated = Enumerable.Range(0, edge.Body.Vertices.Length).Select(i => new BrepVertexId(i))
                .First(v => v != actual.StartVertex && v != actual.EndVertex);
            var vertex = insertion.BindVertex(role, unrelated);
            await Assert.That(insertion.TrySqueezeEdgeWithSite(role, edge, vertex, out var result, out var why, out var site)).IsFalse();
            await Assert.That(result).IsNull();
            await Assert.That(why).IsEqualTo(BrepInsertionSqueezeFailure.VertexNotOnEdge);
            await Assert.That(site.Point!.Value).IsEqualTo(edge.Body.GetVertex(unrelated).Point);
            await Assert.That(site.Edge == edge.Id).IsEqualTo(role == BrepInsertionBody.Target);
            await Assert.That(site.Vertex == vertex.Id).IsEqualTo(role == BrepInsertionBody.Target);
            var face = insertion.BindFace(role, new(0));
            var outer = insertion.GetFaceFailureSite(face, new(17, 18, 19));
            var merged = site.FillMissing(outer);
            await Assert.That(merged.Face == face.Face).IsEqualTo(role == BrepInsertionBody.Target);
            await Assert.That(merged with { Face = null }).IsEqualTo(site);
            await Assert.That(insertion.GetFaceFailureSite(face).IsEmpty).IsEqualTo(role != BrepInsertionBody.Target);
        }
    }

    [Test]
    public async Task A_wire_head_refusal_identifies_the_deleted_end_where_there_is_no_successor()
    {
        BrepVertex[] vertices = [new(new(0, 0, 0)), new(new(.0003, 0, 0)), new(new(1, 0, 0))];
        BrepEdge[] edges =
        [
            new(new LineSegment3d(vertices[0].Point, vertices[1].Point), new(0, 1), new(0), new(1)),
            new(new LineSegment3d(vertices[1].Point, vertices[2].Point), new(0, 1), new(1), new(2)),
        ];
        var wire = new Brep(vertices, edges, [], [], [new(new(0), [], [new(0), new(1)])], [new(true, [new(0)])]);
        var insertion = new BrepBlendInsertion(new(), wire, wire, wire);
        var role = BrepInsertionBody.Target;
        await Assert.That(insertion.TrySqueezeEdgeWithSite(role, insertion.BindEdge(role, new(0)), insertion.BindVertex(role, new(1)),
            out var result, out var failure, out var site)).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(failure!.Value).IsEqualTo(BrepInsertionSqueezeFailure.WireEndSqueezed);
        await Assert.That(site).IsEqualTo(new BrepFailureSite(Edge: new(0), Vertex: new(0), Point: vertices[0].Point));
    }
}