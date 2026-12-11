// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the raw topology squeeze in wire_edge_contraction.rs via the insertion role adapter.

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepInsertionSqueezeTests
{
    [Test]
    [Arguments("head-middle", 0)]
    [Arguments("head-end", 1)]
    [Arguments("nonhead-end", 1)]
    [Arguments("single", 0)]
    public async Task Should_use_the_selected_survivor_and_the_native_wire_head_rule(string scenario, int keep)
    {
        var expected = (await SolidCoreReference.ReadObservations("wire_edge_contraction", "TEDTOOLKIT_WIRE_EDGE_CONTRACTION_REFERENCE"))[scenario];
        var points = scenario switch
        {
            "head-middle" => new[] { 0d, .0003, 1, -1 },
            "single" => [0d, .0003], _ => [0d, .0003, 1],
        };
        (int A, int B)[] links = scenario switch
        {
            "head-middle" => [(0,1), (0,3), (1,2)], "single" => [(0,1)], _ => [(0,1), (1,2)],
        };
        var vertices = points.Select(x => new BrepVertex(new(x,0,0)) { Tolerance = .001 }).ToArray();
        var edges = links.Select(pair => new BrepEdge(new LineSegment3d(vertices[pair.A].Point, vertices[pair.B].Point),
            new(0,1), new(pair.A), new(pair.B)) { Tolerance = .001 }).ToArray();
        if (scenario == "head-middle")
            edges[0] = edges[0] with { Curve = new Line3d(vertices[0].Point, new(1,0,0)), Interval = new(0, points[1]) };
        var head = scenario == "nonhead-end" ? 1 : 0;
        var wires = Enumerable.Range(0, edges.Length).OrderBy(i => i != head).Select(i => new BrepEdgeId(i)).ToArray();
        var wire = new Brep(vertices, edges, [], [], [new(new(0), [], wires)], [new(true, [new(0)])]);
        var recorder = new Capture();
        var context = new KernelGeometryContext { UserNotifyCallback = recorder };
        var insertion = new BrepBlendInsertion(context, wire, wire, wire);
        const BrepInsertionBody role = BrepInsertionBody.Intermediate;
        var edge = insertion.BindEdge(role, new(0));
        var survivor = insertion.BindVertex(role, new(keep));
        var deleted = insertion.BindVertex(role, new(1 - keep));
        var ok = insertion.TrySqueezeEdge(role, edge, survivor, out var body, out var failure);
        await Assert.That(ok).IsEqualTo(expected[0] == 0);
        var events = recorder.Events;
        await Assert.That(events.Take(3).Select(e => e.Operation).SequenceEqual([
            KernelNotifyOperation.PreEdit, KernelNotifyOperation.PreEdit, KernelNotifyOperation.RemoveFromBrep])).IsTrue();
        await Assert.That(events[1].Caller).IsEqualTo(edge.Identity);
        await Assert.That(events[2].Data1!.Value).IsEqualTo(edge.Identity);
        await Assert.That(events[2].Data3!.Value.TypeCode).IsEqualTo(14010L);
        if (!ok)
        {
            await Assert.That(body).IsNull();
            await Assert.That(failure!.Value).IsEqualTo(BrepInsertionSqueezeFailure.WireEndSqueezed);
            await Assert.That(events.Count).IsEqualTo(3);
            return;
        }
        await Assert.That(failure).IsNull();
        await Assert.That(events.Count).IsEqualTo(6);
        await Assert.That(events[3]).IsEqualTo(new KernelTopologyChangeEvent(KernelNotifyOperation.MergeInBrep,
            events[0].Caller, survivor.Identity, deleted.Identity, events[0].Caller));
        await Assert.That(events[4].Caller).IsEqualTo(deleted.Identity);
        await Assert.That(events[5].Caller).IsEqualTo(edge.Identity);
        var squeezed = body!;
        await Assert.That(squeezed.Edges.Length).IsEqualTo((int)expected[4]);
        await Assert.That(squeezed.Vertices.Length).IsEqualTo((int)expected[5]);
        await Assert.That(squeezed.Shells[0].WireEdges[0].Index + 1).IsEqualTo((int)expected[6]);
        await Assert.That(squeezed.Vertices[0]).IsEqualTo(vertices[keep]);
        await Assert.That(squeezed.Edges.ToArray().Select(e => e.Curve).SequenceEqual(edges.Skip(1).Select(e => e.Curve))).IsTrue();
        await Assert.That(squeezed.CheckTopology()).IsEmpty();
    }

    [Test]
    public async Task Should_edit_both_face_boundaries_and_refuse_cross_role_or_foreign_operands_before_notifying()
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var recorder = new Capture();
        var context = new KernelGeometryContext { UserNotifyCallback = recorder };
        var view = new BrepBlendInsertion(context, source, source, source);
        var otherContext = new BrepBlendInsertion(new(), source, source, source);
        var otherBody = new BrepBlendInsertion(context, source.WithTolerance(.01), source, source);
        const BrepInsertionBody role = BrepInsertionBody.Target;
        var edge = view.BindEdge(role, new(0));
        var start = source.GetEdge(edge.Id).StartVertex!.Value;
        var end = source.GetEdge(edge.Id).EndVertex!.Value;
        var keep = view.BindVertex(role, end);
        foreach (var foreign in new[] { otherBody.BindVertex(role, end), otherContext.BindVertex(role, end),
            view.BindVertex(BrepInsertionBody.Pseudo, end) })
            await Assert.That(() => view.TrySqueezeEdge(role, edge, foreign, out _, out _)).Throws<ArgumentException>();
        var unrelated = Enumerable.Range(0, source.Vertices.Length).Select(i => new BrepVertexId(i)).First(v => v != end && v != start);
        await Assert.That(view.TrySqueezeEdge(role, edge, view.BindVertex(role, unrelated), out _, out var refusal)).IsFalse();
        await Assert.That(refusal!.Value).IsEqualTo(BrepInsertionSqueezeFailure.VertexNotOnEdge);
        await Assert.That(recorder.Events).IsEmpty();
        await Assert.That(view.TrySqueezeEdge(role, edge, keep, out var result, out _)).IsTrue();
        var squeezed = result!;
        await Assert.That((squeezed.Faces.Length, squeezed.Edges.Length, squeezed.Vertices.Length)).IsEqualTo((6,11,7));
        await Assert.That(squeezed.CheckTopology()).IsEmpty();
        var faces = source.GetRadialEdgeUses(edge.Id).ToArray().Select(use => use.Face).ToArray();
        foreach (var face in faces)
        {
            await Assert.That(squeezed.GetFaceEdgeIds(face).Length).IsEqualTo(3);
            await Assert.That(source.GetFaceEdgeIds(face).Length).IsEqualTo(4);
            await Assert.That(recorder.Events.Count(e => e.Operation == KernelNotifyOperation.PreEdit &&
                e.Caller.TypeCode == 16002 && (uint)e.Caller.Key == (uint)face.Index)).IsEqualTo(2);
        }
    }

    private sealed class Capture : IKernelNotifyCallback
    {
        public List<KernelTopologyChangeEvent> Events { get; } = [];
        public bool Execute(KernelNotifyOperation operation, KernelObjectReference caller, KernelObjectReference? first,
            KernelObjectReference? second, KernelObjectReference? third)
        {
            Events.Add(new(operation, caller, first, second, third));
            return true;
        }
    }
}
