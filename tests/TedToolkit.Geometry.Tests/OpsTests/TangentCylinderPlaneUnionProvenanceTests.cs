// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Uses the tangent cylinder fixtures for SolidCore issues #18639 and #21104.

namespace TedToolkit.Geometry.Tests;

internal sealed class TangentCylinderPlaneUnionProvenanceTests
{
    private const double Contact = 1e-5;

    /// <summary>Transfers retained and split application values across both tangent cylinder seam layouts.</summary>
    [Test]
    [Arguments(false, 5e-6, false)]
    [Arguments(false, 5e-6, true)]
    [Arguments(true, 9e-6, false)]
    [Arguments(true, 9e-6, true)]
    [Arguments(true, Contact, false)]
    [Arguments(true, Contact, true)]
    public async Task Should_carry_tangent_panel_and_cylinder_origins(bool longSeam, double depth, bool cylinderFirst)
    {
        var (cylinder, panel) = Operands(longSeam, depth);
        var calls = new SplitCalls();
        var taggedCylinder = Mark(cylinder, cylinder: true, calls);
        var taggedPanel = Mark(panel, cylinder: false, calls);
        var (first, second) = cylinderFirst ? (taggedCylinder, taggedPanel) : (taggedPanel, taggedCylinder);
        var ordinary = Brep.Boolean(first.Body, second.Body, BrepBooleanOperation.Union, Contact);
        var tracked = BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, Contact);
        var body = tracked.Body;

        await Assert.That(body.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That((body.Faces.Length, body.Edges.Length, body.Vertices.Length))
            .IsEqualTo(longSeam ? (10, 19, 12) : (10, 17, 10));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((2, 0));
        await CheckSameBoundary(ordinary, body);

        var seam = EdgeIds(body).Single(id => body.GetRadialEdgeUses(id).Length == 4);
        var originSeam = EdgeIds(cylinder).Single(id => cylinder.GetRadialEdgeUses(id).ToArray()
            .Select(use => use.Face).Distinct().Count() == 1);
        var seamChildren = EdgesWithOrigin(true, originSeam.Index);
        ParameterInterval[] expectedSpans = longSeam ? [new(0, .1), new(.1, .9), new(.9, 1)] : [new(0, 1)];
        await Assert.That(seamChildren.Select(id => body.GetEdge(id).Interval).SequenceEqual(expectedSpans)).IsTrue();
        await Assert.That(seamChildren.Select(id => tracked.GetEdge<Value>(id)!.SplitStage)
            .SequenceEqual(longSeam ? [0, 2, 4] : [0])).IsTrue();
        await Assert.That(seam).IsEqualTo(seamChildren[longSeam ? 1 : 0]);

        var panelSource = longSeam ? 1 : 2;
        var seamFaces = body.GetRadialEdgeUses(seam).ToArray().Select(use => use.Face).Distinct().ToArray();
        var panelFaces = seamFaces.Select(id => tracked.GetFace<Value>(id)!).Where(value => !value.Cylinder).ToArray();
        await Assert.That(panelFaces.Select(value => value.Source).SequenceEqual([panelSource, panelSource])).IsTrue();
        await Assert.That(panelFaces.Select(value => value.SplitStage).Order().SequenceEqual([0, 1])).IsTrue();
        foreach (var id in FaceIds(body))
        {
            var value = tracked.GetFace<Value>(id)!;
            var source = value.Cylinder ? cylinder : panel;
            await Assert.That(Equals(body.GetFace(id).Surface, source.GetFace(new(value.Source)).Surface)).IsTrue();
            if (value.Cylinder || value.Source != panelSource)
                await Assert.That(value.SplitStage).IsEqualTo(0);
        }

        int[] rails = longSeam ? [5, 7] : [0, 7];
        foreach (var rail in rails)
        {
            var children = EdgesWithOrigin(false, rail);
            await Assert.That(children.Select(id => body.GetEdge(id).Interval)
                .SequenceEqual([new ParameterInterval(0, .5), new(.5, 1)])).IsTrue();
            await Assert.That(children.Select(id => tracked.GetEdge<Value>(id)!.SplitStage).SequenceEqual([0, 2])).IsTrue();
            foreach (var id in children)
                await Assert.That(body.GetRadialEdgeUses(id).ToArray().Any(use =>
                    tracked.GetFace<Value>(use.Face) is { Cylinder: false } owner && owner.Source == panelSource)).IsTrue();
        }
        foreach (var id in EdgeIds(body))
        {
            var value = tracked.GetEdge<Value>(id)!;
            var source = (value.Cylinder ? cylinder : panel).GetEdge(new(value.Source));
            var edge = body.GetEdge(id);
            await Assert.That(edge.Curve.Evaluate(edge.Interval.Midpoint))
                .IsEqualTo(source.Curve.Evaluate(edge.Interval.Midpoint));
        }

        var shared = body.GetEdge(seam);
        var seamStart = shared.StartVertex!.Value;
        var seamEnd = shared.EndVertex!.Value;
        (bool?, bool?) expectedEndpoints = longSeam ? (null, null) : (true, true);
        await Assert.That((tracked.GetVertex<Value>(seamStart)?.Cylinder, tracked.GetVertex<Value>(seamEnd)?.Cylinder))
            .IsEqualTo(expectedEndpoints);
        var vertexValues = VertexIds(body).Where(id => tracked.GetVertex<Value>(id) is not null).ToArray();
        await Assert.That(vertexValues.Length).IsEqualTo(cylinder.Vertices.Length + panel.Vertices.Length);
        foreach (var id in vertexValues)
        {
            var value = tracked.GetVertex<Value>(id)!;
            var original = (value.Cylinder ? cylinder : panel).GetVertex(new(value.Source));
            await Assert.That(body.GetVertex(id).Point).IsEqualTo(original.Point);
            await Assert.That(value.SplitStage).IsEqualTo(0);
        }
        await Assert.That(calls.Count).IsEqualTo(longSeam ? 9 : 5);
        await Assert.That(taggedCylinder.GetEdge<Value>(originSeam)!.SplitStage).IsEqualTo(0);
        await Assert.That(taggedPanel.GetFace<Value>(new(panelSource))!.SplitStage).IsEqualTo(0);

        BrepEdgeId[] EdgesWithOrigin(bool fromCylinder, int index) => EdgeIds(body)
            .Where(id => tracked.GetEdge<Value>(id) is { } value && value.Cylinder == fromCylinder && value.Source == index)
            .OrderBy(id => body.GetEdge(id).Interval.Min).ToArray();
    }

    /// <summary>Honors cancellation before executing application split rules.</summary>
    [Test]
    public async Task Should_leave_tangent_split_rules_unrun_when_cancelled()
    {
        var (cylinder, panel) = Operands(true, Contact);
        var calls = new SplitCalls();
        var first = Mark(cylinder, cylinder: true, calls);
        var second = Mark(panel, cylinder: false, calls);

        await Assert.That(() => BrepProvenance.Boolean(first, second, BrepBooleanOperation.Union, Contact,
            new CancellationToken(canceled: true))).Throws<OperationCanceledException>();
        await Assert.That(calls.Count).IsEqualTo(0);
    }

    private static async Task CheckSameBoundary(Brep expected, Brep actual)
    {
        await Assert.That(actual.Tolerance).IsEqualTo(expected.Tolerance);
        await Assert.That(actual.Vertices.ToArray().Select(vertex => (vertex.Point, vertex.Tolerance))
            .SequenceEqual(expected.Vertices.ToArray().Select(vertex => (vertex.Point, vertex.Tolerance)))).IsTrue();
        await Assert.That(actual.Loops.Length).IsEqualTo(expected.Loops.Length);
        foreach (var id in FaceIds(actual))
        {
            var a = actual.GetFace(id);
            var b = expected.GetFace(id);
            await Assert.That(Equals(a.Surface, b.Surface) && a.Loops.ToArray().SequenceEqual(b.Loops.ToArray())).IsTrue();
            foreach (var loopId in a.Loops.ToArray())
            {
                var x = actual.GetLoop(loopId);
                var y = expected.GetLoop(loopId);
                await Assert.That((x.TrimCount, x.Vertex)).IsEqualTo((y.TrimCount, y.Vertex));
                for (var i = 0; i < x.TrimCount; i++)
                {
                    var p = x.GetTrim(i);
                    var q = y.GetTrim(i);
                    await Assert.That((p.Edge, p.SingularVertex, p.IsReversed)).IsEqualTo((q.Edge, q.SingularVertex, q.IsReversed));
                    await Assert.That(p.ParameterCurve is not null).IsEqualTo(q.ParameterCurve is not null);
                    if (p.ParameterCurve is not null)
                        foreach (var t in new[] { 0d, .5, 1 })
                            await Assert.That(actual.EvaluateParameterTrim(p, t)).IsEqualTo(expected.EvaluateParameterTrim(q, t));
                }
            }
        }
        foreach (var id in EdgeIds(actual))
        {
            var a = actual.GetEdge(id);
            var b = expected.GetEdge(id);
            await Assert.That((a.StartVertex, a.EndVertex, a.Interval, a.Tolerance))
                .IsEqualTo((b.StartVertex, b.EndVertex, b.Interval, b.Tolerance));
            await Assert.That(a.Curve.Evaluate(a.Interval.Min)).IsEqualTo(b.Curve.Evaluate(b.Interval.Min));
            await Assert.That(a.Curve.Evaluate(a.Interval.Midpoint)).IsEqualTo(b.Curve.Evaluate(b.Interval.Midpoint));
            await Assert.That(a.Curve.Evaluate(a.Interval.Max, SplineKnotSide.Left))
                .IsEqualTo(b.Curve.Evaluate(b.Interval.Max, SplineKnotSide.Left));
            await Assert.That(actual.GetRadialEdgeUses(id).ToArray().SequenceEqual(expected.GetRadialEdgeUses(id).ToArray())).IsTrue();
        }
    }

    private static (Brep Cylinder, Brep Panel) Operands(bool longSeam, double depth)
    {
        if (!longSeam)
            return (BrepPrimitives.CreateCylinder(Frame3d.Identity, 1, 1),
                BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1 - depth, -.5, 0)), 1, 1, 1));
        if (!Frame3d.TryCreateOrthonormal(new(-5, 15, 15 - depth), new(0, 0, -1), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("The long cylinder fixture requires an orthonormal frame.");
        return (BrepPrimitives.CreateCylinder(frame, 5, 50), BrepPrimitives.CreateBox(Frame3d.Identity, 40, 30, 10));
    }

    private static BrepProvenance Mark(Brep body, bool cylinder, SplitCalls calls)
    {
        var snapshot = new BrepProvenance(body);
        foreach (var id in FaceIds(body))
            snapshot = snapshot.WithFace(id, new Value(cylinder, id.Index, 0, calls));
        foreach (var id in EdgeIds(body))
            snapshot = snapshot.WithEdge(id, new Value(cylinder, id.Index, 0, calls));
        foreach (var id in VertexIds(body))
            snapshot = snapshot.WithVertex(id, new Value(cylinder, id.Index, 0, calls));
        return snapshot;
    }

    private static IEnumerable<BrepFaceId> FaceIds(Brep body) =>
        Enumerable.Range(0, body.Faces.Length).Select(i => new BrepFaceId(i));

    private static IEnumerable<BrepEdgeId> EdgeIds(Brep body) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i));

    private static IEnumerable<BrepVertexId> VertexIds(Brep body) =>
        Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i));

    private sealed class SplitCalls
    {
        internal int Count;
    }

    private sealed record Value(bool Cylinder, int Source, int SplitStage, SplitCalls Calls) : IBrepProvenance<Value>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 719;

        public Value Split(Value? child)
        {
            Interlocked.Increment(ref Calls.Count);
            return this with { SplitStage = Math.Max(SplitStage, child?.SplitStage ?? 0) + 1 };
        }

        public Value Merge(Value? survivor) => throw new InvalidOperationException("Tangent ownership carries split values.");

        public Value Coincident(Value? survivor) => throw new InvalidOperationException("The panel guide has no original edge value.");
    }
}
