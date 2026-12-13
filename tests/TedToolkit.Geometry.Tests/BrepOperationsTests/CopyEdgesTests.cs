using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class CopyEdgesTests
{
    private static readonly BrepEdgeMassAttribute EdgeMass = new(2, .1);
    private static readonly BrepVertexMassAttribute StartMass = new(3, .2);
    private static readonly BrepVertexMassAttribute EndMass = new(4, .3);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_match_trimmed_wire_copying_and_preserve_input_order(bool append)
    {
        var native = await SolidCoreReference.ReadObservations("edge_wire_copies", "TEDTOOLKIT_EDGE_WIRE_COPIES_REFERENCE");
        var observed = native[append ? "append" : "wires"];
        var source = Source();
        var destination = append ? BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 0, 0)), 2, 2, 3) : null;
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var target = destination is null ? null : BrepConverter.ToRecordWithRadialUses(destination);
        BrepEdgeId[] selection = append ? [new(0), new(2)] : [new(2), new(0), new(1), new(0)];
        var result = BrepOperations.CopyEdges(record, selection, target);
        var copied = BrepConverter.ToKernel(result.Body, validateTopology: true);
        await Assert.That(copied.Faces.Length).IsEqualTo((int)observed[0]);
        await Assert.That(copied.Edges.Length).IsEqualTo((int)observed[1]);
        await Assert.That(copied.Vertices.Length).IsEqualTo((int)observed[2]);
        await Assert.That(copied.CheckBrep(BrepValidationLevel.Full).IsValid).IsEqualTo(observed[3] == 1);
        await Assert.That(result.Edges.Length).IsEqualTo((int)observed[4]);

        for (var i = 0; i < result.Edges.Length; i++)
        {
            var offset = 5 + 19 * i;
            var id = result.Edges[i];
            var edge = copied.GetEdge(id);
            await Assert.That(id.Index).IsEqualTo((destination?.Edges.Length ?? 0) + i);
            await Assert.That(edge.Curve is BSplineCurve).IsTrue();
            await Assert.That(copied.GetRadialEdgeUses(id).Length).IsEqualTo(0);
            await Assert.That(edge.StartVertex == edge.EndVertex).IsEqualTo(observed[offset] == 1);
            await Assert.That(edge.Interval.Min).IsEqualTo(observed[offset + 1]);
            await Assert.That(edge.Interval.Max).IsEqualTo(observed[offset + 2]);
            await Assert.That(Math.Abs(copied.GetEdgeLength(id, 1e-9) - observed[offset + 3])).IsLessThanOrEqualTo(2e-7);
            await Assert.That(edge.MassAttribute).IsEqualTo(EdgeMass);
            await Assert.That(copied.GetVertex(edge.StartVertex!.Value).MassAttribute).IsEqualTo(StartMass);
            if (edge.StartVertex != edge.EndVertex)
                await Assert.That(copied.GetVertex(edge.EndVertex!.Value).MassAttribute).IsEqualTo(EndMass);
            for (var station = 0; station <= 4; station++)
            {
                var index = offset + 4 + station * 3;
                var expected = new Point3d(observed[index], observed[index + 1], observed[index + 2]);
                var actual = edge.Curve.Evaluate(edge.Interval.Evaluate(station / 4d), SplineKnotSide.Right);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(1e-8);
            }
        }
        if (append)
        {
            await Assert.That(copied.GetMaterialCensus()).IsEqualTo(destination!.GetMaterialCensus());
            await Assert.That(destination.Edges.Length).IsEqualTo(12);
            var none = BrepOperations.CopyEdges(record, [], result.Body);
            await Assert.That(ReferenceEquals(none.Body, result.Body)).IsTrue();
            await Assert.That(none.Edges.Length).IsEqualTo((int)native["empty-selection"][4]);
        }
        else
        {
            var first = copied.GetEdge(result.Edges[1]);
            var second = copied.GetEdge(result.Edges[3]);
            await Assert.That(first.StartVertex == second.StartVertex).IsFalse();
            await Assert.That(first.EndVertex == second.EndVertex).IsFalse();
        }
        await Assert.That(source.Edges.Length).IsEqualTo(3);
    }

    [Test]
    [Arguments("detached")]
    [Arguments("append")]
    [Arguments("same-snapshot")]
    public async Task Should_carry_reference_values_to_independent_wire_sites(string target)
    {
        // The saved wire-copy selection has a rational edge, an open line twice, and a closed circle.
        var topology = Source();
        var source = new BrepProvenance(topology);
        var edges = Enumerable.Range(0, topology.Edges.Length).Select(i => new WireCopyValue(10 + i)).ToArray();
        var vertices = Enumerable.Range(0, topology.Vertices.Length).Select(i => new WireCopyValue(20 + i)).ToArray();
        for (var i = 0; i < edges.Length; i++)
            source = source.WithEdge(new(i), edges[i]);
        for (var i = 0; i < vertices.Length; i++)
            source = source.WithVertex(new(i), vertices[i]);

        var existing = new WireCopyValue(31);
        var destination = target switch
        {
            "append" => new BrepProvenance(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(10, 0, 0)), 2, 2, 3))
                .WithEdge(new(0), existing).WithVertex(new(0), existing).WithFace(new(0), existing),
            "same-snapshot" => source,
            _ => null,
        };
        BrepEdgeId[] selection = [new(2), new(0), new(1), new(0)];
        var (result, copies) = source.CopyEdges(selection, destination);
        var edgeOffset = destination?.Body.Edges.Length ?? 0;
        var vertexOffset = destination?.Body.Vertices.Length ?? 0;
        await Assert.That(copies.Length).IsEqualTo(selection.Length);
        var sites = new HashSet<BrepVertexId>();
        for (var i = 0; i < copies.Length; i++)
        {
            var original = topology.GetEdge(selection[i]);
            var copy = result.Body.GetEdge(copies[i]);
            var start = copy.StartVertex!.Value;
            var end = copy.EndVertex!.Value;
            await Assert.That(copies[i].Index).IsEqualTo(edgeOffset + i);
            await Assert.That(ReferenceEquals(result.GetEdge<WireCopyValue>(copies[i]), edges[selection[i].Index])).IsTrue();
            await Assert.That(start.Index).IsGreaterThanOrEqualTo(vertexOffset);
            await Assert.That(sites.Add(start)).IsTrue();
            await Assert.That(ReferenceEquals(result.GetVertex<WireCopyValue>(start), vertices[original.StartVertex!.Value.Index])).IsTrue();
            await Assert.That(start == end).IsEqualTo(original.StartVertex == original.EndVertex);
            if (start != end)
            {
                await Assert.That(end.Index).IsGreaterThanOrEqualTo(vertexOffset);
                await Assert.That(sites.Add(end)).IsTrue();
                await Assert.That(ReferenceEquals(result.GetVertex<WireCopyValue>(end), vertices[original.EndVertex!.Value.Index])).IsTrue();
            }
        }
        await Assert.That(result.Body.Vertices.Length).IsEqualTo(vertexOffset + sites.Count);
        BrepConverter.ToRecordWithRadialUses(result.Body).ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(ReferenceEquals(source.Body, topology)).IsTrue();
        await Assert.That(ReferenceEquals(source.GetEdge<WireCopyValue>(new(0)), edges[0])).IsTrue();

        if (destination is not null)
        {
            var expectedEdge = target == "append" ? existing : edges[0];
            var expectedVertex = target == "append" ? existing : vertices[0];
            await Assert.That(ReferenceEquals(result.GetEdge<WireCopyValue>(new(0)), expectedEdge)).IsTrue();
            await Assert.That(ReferenceEquals(result.GetVertex<WireCopyValue>(new(0)), expectedVertex)).IsTrue();
            await Assert.That(ReferenceEquals(destination.GetEdge<WireCopyValue>(new(0)), expectedEdge)).IsTrue();
            await Assert.That(ReferenceEquals(destination.GetVertex<WireCopyValue>(new(0)), expectedVertex)).IsTrue();
            if (target == "append")
                await Assert.That(ReferenceEquals(result.GetFace<WireCopyValue>(new(0)), existing)).IsTrue();
            var (unchanged, none) = source.CopyEdges([], destination);
            await Assert.That(ReferenceEquals(unchanged, destination) && none.IsEmpty).IsTrue();
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_carry_end_values_only_when_both_wires_have_distinct_endpoints(bool sourceClosed)
    {
        // Build the same short line with different body tolerances to exercise both topology combinations.
        const double looseTolerance = .001;
        var open = Wire(new LineSegment3d(default, new(.0001, 0, 0)), new(0, 1));
        var empty = open.CopyEdges([]).Body;
        var loose = empty.WithTolerance(looseTolerance);
        var id = new BrepEdgeId(0);
        var body = sourceClosed ? open.CopyEdges([id], loose).Body : open;
        var edge = body.GetEdge(id);
        await Assert.That(edge.StartVertex == edge.EndVertex).IsEqualTo(sourceClosed);
        var first = new WireCopyValue(41);
        var last = new WireCopyValue(42);
        var edgeValue = new WireCopyValue(43);
        var source = new BrepProvenance(body).WithEdge(id, edgeValue).WithVertex(edge.StartVertex!.Value, first);
        if (!sourceClosed)
            source = source.WithVertex(edge.EndVertex!.Value, last);

        var (result, ids) = source.CopyEdges([id], new(sourceClosed ? empty : loose));
        var copy = result.Body.GetEdge(ids.Single());
        await Assert.That(copy.StartVertex == copy.EndVertex).IsEqualTo(!sourceClosed);
        await Assert.That(ReferenceEquals(result.GetEdge<WireCopyValue>(ids[0]), edgeValue)).IsTrue();
        await Assert.That(ReferenceEquals(result.GetVertex<WireCopyValue>(copy.StartVertex!.Value), first)).IsTrue();
        if (sourceClosed)
            await Assert.That(result.GetVertex<WireCopyValue>(copy.EndVertex!.Value)).IsNull();
        else
        {
            await Assert.That(ReferenceEquals(result.GetVertex<WireCopyValue>(copy.EndVertex!.Value), first)).IsTrue();
            await Assert.That(ReferenceEquals(source.GetVertex<WireCopyValue>(edge.EndVertex!.Value), last)).IsTrue();
        }
    }

    [Test]
    public async Task Should_refuse_invalid_selection_and_cancel_before_copying()
    {
        var source = Source();
        await Assert.That(() => source.CopyEdges([new(0), new(10)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.CopyEdges([new(0)], cancellationToken: new CancellationToken(canceled: true)))
            .Throws<OperationCanceledException>();
        var value = new WireCopyValue(51);
        var attributed = new BrepProvenance(source).WithEdge(new(0), value);
        await Assert.That(() => attributed.CopyEdges([new(0), new(10)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => attributed.CopyEdges([new(0)], cancellationToken: new CancellationToken(canceled: true)))
            .Throws<OperationCanceledException>();
        await Assert.That(ReferenceEquals(attributed.GetEdge<WireCopyValue>(new(0)), value)).IsTrue();
        await Assert.That(source.Edges.Length).IsEqualTo(3);
    }

    private sealed record WireCopyValue(int Value) : IBrepProvenance<WireCopyValue>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 60;

        public WireCopyValue? Split(WireCopyValue? child) => throw new InvalidOperationException("Unexpected split rule during copy.");
        public WireCopyValue? Merge(WireCopyValue? survivor) => throw new InvalidOperationException("Unexpected merge rule during copy.");
        public WireCopyValue? Coincident(WireCopyValue? survivor) => throw new InvalidOperationException("Unexpected coincidence rule during copy.");
    }

    private static Brep Source()
    {
        var line = new LineSegment3d(new(0, 1, 0), new(4, 3, 1));
        var circle = new Circle3d(Frame3d.Identity, 2);
        var rational = new BSplineCurve(2, [new(0, 0, 1), new(4, 2, 2), new(3, 1.5, 2)], [2, 2, 2, 6, 6, 6], [1, .5, 2]);
        return BrepStitcher.Compose([Wire(line, new(.25, .75)), Wire(circle, new(0, Math.Tau), closed: true), Wire(rational, new(2.5, 5.5))]);
    }

    private static Brep Wire(ICurve3d curve, ParameterInterval interval, bool closed = false)
    {
        var start = new BrepVertex(curve.Evaluate(interval.Min, SplineKnotSide.Right)) { MassAttribute = StartMass };
        var end = new BrepVertex(curve.Evaluate(interval.Max, SplineKnotSide.Left)) { MassAttribute = EndMass };
        var edge = new BrepEdge(curve, interval, new(0), new(closed ? 0 : 1)) { MassAttribute = EdgeMass };
        return new(closed ? [start] : [start, end], [edge], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
    }
}
