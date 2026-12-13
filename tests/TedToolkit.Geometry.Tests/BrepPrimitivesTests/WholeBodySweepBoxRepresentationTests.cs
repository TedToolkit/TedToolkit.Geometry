using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class WholeBodySweepBoxRepresentationTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_export_the_native_box_sweep_line_carriers_and_analytic_wall_charts(bool detachedWire)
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
        var raw = BrepConverter.ToRecordWithRadialUses(body!);
        var rawCount = observations["runtime-counts"].Select(count => (int)count).ToArray();
        await Assert.That(new[] { raw.Faces.Length, raw.Edges.Length, raw.Vertices.Length }.SequenceEqual(rawCount)).IsTrue();

        var (record, order) = BrepConverter.ToRecordWithOrder(body!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var restored = BrepConverter.ToKernel(record, validateTopology: true);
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

        for (var i = 0; i < record.Vertices.Length; i++)
        {
            var expected = vertices[i].GetProperty("point");
            var point = record.Vertices[i].Point;
            await Assert.That(point.X).IsEqualTo(expected[0].GetDouble());
            await Assert.That(point.Y).IsEqualTo(expected[1].GetDouble());
            await Assert.That(point.Z).IsEqualTo(expected[2].GetDouble());
        }
        for (var i = 0; i < record.Edges.Length; i++)
        {
            var expected = edges[i];
            var edge = record.Edges[i];
            var expectedCarrier = expected.GetProperty("curve");
            var isSpline = expectedCarrier.GetProperty("kind").GetString() == "spline";
            var modeled = restored.GetEdge(new(i));
            if (isSpline)
            {
                await Assert.That(edge.Curve is SplineCurveRecord).IsTrue();
                var points = expectedCarrier.GetProperty("points");
                await Assert.That(modeled.Curve.Evaluate(modeled.Curve.DomainStart)).IsEqualTo(ReadPoint(points[0]));
                await Assert.That(modeled.Curve.Evaluate(modeled.Curve.DomainEnd)).IsEqualTo(ReadPoint(points[points.GetArrayLength() - 1]));
            }
            else
            {
                await Assert.That(edge.Curve is SegmentRecord).IsTrue();
                var carrier = (SegmentRecord)edge.Curve;
                await Assert.That(new Point3d(carrier.Start.X, carrier.Start.Y, carrier.Start.Z))
                    .IsEqualTo(ReadPoint(expectedCarrier.GetProperty("start")));
                await Assert.That(new Point3d(carrier.End.X, carrier.End.Y, carrier.End.Z))
                    .IsEqualTo(ReadPoint(expectedCarrier.GetProperty("end")));
            }
            var interval = modeled.Interval;
            await Assert.That(interval.Min).IsEqualTo(expected.GetProperty("interval")[0].GetDouble());
            await Assert.That(interval.Max).IsEqualTo(expected.GetProperty("interval")[1].GetDouble());
            await Assert.That(edge.StartVertex).IsEqualTo(expected.GetProperty("vertices")[0].GetInt32());
            await Assert.That(edge.EndVertex).IsEqualTo(expected.GetProperty("vertices")[1].GetInt32());
            await Assert.That(edge.Uses.HasValue).IsTrue();
            var uses = edge.Uses.GetValueOrDefault();
            var pin = expected.GetProperty("uses");
            await Assert.That(uses.Length).IsEqualTo(pin.GetArrayLength());
            for (var j = 0; j < uses.Length; j++)
            {
                await Assert.That(uses[j].Face).IsEqualTo(pin[j].GetProperty("face").GetInt32());
                await Assert.That(uses[j].LoopIndex).IsEqualTo(pin[j].GetProperty("loop").GetInt32());
                await Assert.That(uses[j].TrimIndex).IsEqualTo(pin[j].GetProperty("position").GetInt32());
                await Assert.That(uses[j].IsUpper).IsEqualTo(pin[j].GetProperty("upper").GetBoolean());
            }
        }
        for (var i = 0; i < record.Faces.Length; i++)
        {
            var face = restored.GetFace(new(i));
            await Assert.That(face.Plane is not null).IsTrue();
            var plane = face.Plane!;
            var expectedPlane = faces[i].GetProperty("surface");
            await Assert.That(plane.Origin).IsEqualTo(ReadPoint(expectedPlane.GetProperty("origin")));
            var scaleU = plane.AxisU.Length;
            var scaleV = plane.AxisV.Length;
            await Assert.That(plane.AxisU.Scale(1 / scaleU)).IsEqualTo(ReadPoint(expectedPlane.GetProperty("u_axis")).OffsetFrom(default));
            await Assert.That(plane.AxisV.Scale(1 / scaleV)).IsEqualTo(ReadPoint(expectedPlane.GetProperty("v_axis")).OffsetFrom(default));
            var domain = face.ModeledDomain!.Value;
            var expectedDomain = faces[i].GetProperty("domain");
            await Assert.That(domain.U.Min * scaleU).IsEqualTo(expectedDomain[0][0].GetDouble());
            await Assert.That(domain.U.Max * scaleU).IsEqualTo(expectedDomain[0][1].GetDouble());
            await Assert.That(domain.V.Min * scaleV).IsEqualTo(expectedDomain[1][0].GetDouble());
            await Assert.That(domain.V.Max * scaleV).IsEqualTo(expectedDomain[1][1].GetDouble());
            var loops = faces[i].GetProperty("loops");
            await Assert.That(record.Faces[i].Loops.Length).IsEqualTo(loops.GetArrayLength());
            for (var li = 0; li < loops.GetArrayLength(); li++)
            {
                var expected = loops[li].GetProperty("edges");
                var trims = record.Loops[record.Faces[i].Loops[li]].Trims;
                var restoredLoop = restored.GetLoop(new(record.Faces[i].Loops[li]));
                await Assert.That(trims.Length).IsEqualTo(expected.GetArrayLength());
                for (var ti = 0; ti < trims.Length; ti++)
                {
                    await Assert.That(trims[ti].Edge).IsEqualTo(expected[ti].GetProperty("edge").GetInt32());
                    await Assert.That(trims[ti].IsReversed).IsEqualTo(!expected[ti].GetProperty("forward").GetBoolean());
                    var trim = restoredLoop.GetTrim(ti);
                    var edge = restored.GetEdge(trim.Edge!.Value);
                    var a = trim.ParameterCurve.Evaluate(edge.Interval.Min, SplineKnotSide.Right);
                    var b = trim.ParameterCurve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
                    var uv = expected[ti].GetProperty("pcurve").GetProperty("points");
                    await Assert.That(a.X * scaleU).IsEqualTo(uv[0][0].GetDouble());
                    await Assert.That(a.Y * scaleV).IsEqualTo(uv[0][1].GetDouble());
                    await Assert.That(b.X * scaleU).IsEqualTo(uv[uv.GetArrayLength() - 1][0].GetDouble());
                    await Assert.That(b.Y * scaleV).IsEqualTo(uv[uv.GetArrayLength() - 1][1].GetDouble());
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

        await Assert.That(restored.Edges.Length).IsEqualTo(record.Edges.Length);
    }

    private static Point3d ReadPoint(JsonElement value) => new(value[0].GetDouble(), value[1].GetDouble(), value[2].GetDouble());
}
