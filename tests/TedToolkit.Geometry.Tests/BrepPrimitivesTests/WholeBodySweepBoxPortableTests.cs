using System.Text.Json;
using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class WholeBodySweepBoxPortableTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_export_the_native_box_sweep_shell_and_edge_copies_in_canonical_order(bool detachedWire)
    {
        var (fixture, environment) = detachedWire
            ? ("whole_body_sweep_mixed_box_portable", "TEDTOOLKIT_WHOLE_BODY_SWEEP_MIXED_BOX_PORTABLE_REFERENCE")
            : ("whole_body_sweep_box_portable", "TEDTOOLKIT_WHOLE_BODY_SWEEP_BOX_PORTABLE_REFERENCE");
        var (native, observations) = await SolidCoreReference.ReadRecord(fixture, environment, "boxed-sheet");
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        if (detachedWire)
        {
            var a = new Point3d(12, 15, 0);
            var b = new Point3d(15, 15, 0);
            var wire = new Brep([new(a), new(b)], [new(new LineSegment3d(a, b), new(0, 1), new(0), new(1))], [], [],
                [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
            source = BrepStitcher.Compose([source, wire]);
        }
        await Assert.That(source.TrySweepPlanarBody(new(0, 0, 4), out var body)).IsTrue();
        await ReadNativeRadialFindings(body!);
        var raw = BrepConverter.ToRecordWithRadialUses(body!);
        var rawCount = observations["runtime-counts"].Select(count => (int)count).ToArray();
        await Assert.That(new[] { raw.Faces.Length, raw.Edges.Length, raw.Vertices.Length }.SequenceEqual(rawCount)).IsTrue();

        var (record, order) = BrepConverter.ToRecordWithOrder(body!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var vertices = native.GetProperty("vertices");
        var edges = native.GetProperty("edges");
        var faces = native.GetProperty("faces");
        var shells = native.GetProperty("shells");
        await Assert.That(record.Vertices.Length).IsEqualTo(vertices.GetArrayLength());
        await Assert.That(record.Edges.Length).IsEqualTo(edges.GetArrayLength());
        await Assert.That(record.Faces.Length).IsEqualTo(faces.GetArrayLength());
        await Assert.That(record.Shells.Length).IsEqualTo(shells.GetArrayLength());
        await Assert.That(record.Regions.Length).IsEqualTo(native.GetProperty("regions").GetArrayLength());
        await Assert.That(record.Regions[0].IsExterior).IsTrue();

        var pinPoints = vertices.EnumerateArray().Select(vertex => ReadPoint(vertex.GetProperty("point"))).ToHashSet();
        foreach (var vertex in record.Vertices)
        {
            var point = vertex.Point;
            await Assert.That(pinPoints.Remove(new(point.X, point.Y, point.Z))).IsTrue();
        }
        var carrierReversed = new bool[record.Edges.Length];
        for (var i = 0; i < record.Edges.Length; i++)
        {
            var expected = edges[i];
            var edge = record.Edges[i];
            var nativeVertices = expected.GetProperty("vertices");
            var a = ReadPoint(vertices[nativeVertices[0].GetInt32()].GetProperty("point"));
            var b = ReadPoint(vertices[nativeVertices[1].GetInt32()].GetProperty("point"));
            var p = record.Vertices[edge.StartVertex!.Value].Point;
            var q = record.Vertices[edge.EndVertex!.Value].Point;
            Point3d start = new(p.X, p.Y, p.Z);
            Point3d end = new(q.X, q.Y, q.Z);
            carrierReversed[i] = start == b && end == a;
            await Assert.That((start == a && end == b) || carrierReversed[i]).IsTrue().Because($"native canonical edge {i}");
            await Assert.That(edge.Uses.HasValue).IsTrue();
            var uses = edge.Uses.GetValueOrDefault();
            var pin = expected.GetProperty("uses");
            await Assert.That(uses.Length).IsEqualTo(pin.GetArrayLength());
            for (var j = 0; j < uses.Length; j++)
            {
                await Assert.That(uses[j].Face).IsEqualTo(pin[j].GetProperty("face").GetInt32());
                await Assert.That(uses[j].LoopIndex).IsEqualTo(pin[j].GetProperty("loop").GetInt32());
                await Assert.That(uses[j].TrimIndex).IsEqualTo(pin[j].GetProperty("position").GetInt32());
                await Assert.That(uses[j].IsUpper ^ carrierReversed[i]).IsEqualTo(pin[j].GetProperty("upper").GetBoolean());
            }
        }
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var loops = faces[i].GetProperty("loops");
            await Assert.That(record.Faces[i].Loops.Length).IsEqualTo(loops.GetArrayLength());
            for (var li = 0; li < loops.GetArrayLength(); li++)
            {
                var expected = loops[li].GetProperty("edges");
                var trims = record.Loops[record.Faces[i].Loops[li]].Trims;
                await Assert.That(trims.Length).IsEqualTo(expected.GetArrayLength());
                for (var ti = 0; ti < trims.Length; ti++)
                {
                    await Assert.That(trims[ti].Edge).IsEqualTo(expected[ti].GetProperty("edge").GetInt32());
                    await Assert.That(trims[ti].IsReversed ^ carrierReversed[trims[ti].Edge!.Value])
                        .IsEqualTo(!expected[ti].GetProperty("forward").GetBoolean());
                }
            }
        }
        for (var i = 0; i < record.Shells.Length; i++)
        {
            var same = shells[i].GetProperty("faces");
            var sides = record.Shells[i].Faces;
            await Assert.That(sides.Length).IsEqualTo(same.GetArrayLength());
            for (var j = 0; j < sides.Length; j++)
            {
                await Assert.That(sides[j].Face).IsEqualTo(same[j].GetProperty("face").GetInt32());
                await Assert.That(sides[j].IsReversed).IsEqualTo(!same[j].GetProperty("forward").GetBoolean());
            }
        }

        var expectedGroups = observations["edge-sources"].Select((id, index) => (id, index))
            .GroupBy(item => item.id).Select(group => group.Select(item => item.index).ToArray()).ToList();
        var actualGroups = order.Edges.Select((id, index) => (id, index))
            .GroupBy(item => item.id).Select(group => group.Select(item => item.index).ToArray()).ToList();
        await Assert.That(actualGroups.Count).IsEqualTo(expectedGroups.Count);
        foreach (var expected in expectedGroups)
            await Assert.That(actualGroups.Any(group => group.SequenceEqual(expected))).IsTrue();

        var restored = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(restored.Edges.Length).IsEqualTo(record.Edges.Length);
    }

    private static async Task ReadNativeRadialFindings(Brep body)
    {
        // Pinned assert_valid/edge.rs reports the same two decreasing sectors on both raw sheets.
        var validation = body.CheckBrep(BrepValidationLevel.Full, BrepToleranceScope.Body);
        await Assert.That(validation.GeometryChecked).IsTrue();
        await Assert.That(validation.IsValid).IsFalse();
        await Assert.That(validation.Findings.Count).IsEqualTo(2);
        var spans = new HashSet<(Point3d Lower, Point3d Upper)>
        {
            (new(3, 7, 0), new(3, 7, 2)),
            (new(0, 7, 0), new(0, 7, 2)),
        };
        foreach (var finding in validation.Findings)
        {
            await Assert.That(finding.Kind).IsEqualTo(BrepValidationKind.EdgeRadialOrder);
            var id = new BrepEdgeId(finding.Index);
            var edge = body.GetEdge(id);
            var start = body.GetVertex(edge.StartVertex!.Value).Point;
            var end = body.GetVertex(edge.EndVertex!.Value).Point;
            await Assert.That(spans.Remove(start.Z < end.Z ? (start, end) : (end, start))).IsTrue();
            var order = body.CheckEdgeRadialOrder(id);
            await Assert.That(order.Status).IsEqualTo(BrepEdgeRadialOrderStatus.OutOfOrder);
            await Assert.That(Math.Abs(order.AngleDecrease.GetValueOrDefault() - 3 * Math.PI / 2))
                .IsLessThanOrEqualTo(1e-12);
        }
        await Assert.That(spans).IsEmpty();
    }

    private static Point3d ReadPoint(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble(), value[2].GetDouble());
}
