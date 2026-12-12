using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class WholeBodySweepThroughPortableTests
{
    [Test]
    public async Task Should_export_the_pinned_compact_record_of_a_wire_swept_through_a_box()
    {
        var (capture, _) = await SolidCoreReference.ReadRecord("whole_body_sweep_through_current",
            "TEDTOOLKIT_WHOLE_BODY_SWEEP_REFERENCE", "intersect-box-through-compact");
        var expected = BrepConverter.FromSolidCoreRecord(capture);
        Point3d start = new(-1, 3, 0), end = new(4, 3, 0);
        var wire = new Brep([new(start), new(end)],
            [new(new LineSegment3d(start, end), new(0, 1), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 7, 2);
        var source = BrepStitcher.Compose([box, wire]);
        await Assert.That(source.TrySweepPlanarBody(new(0, 0, 4), out var result)).IsTrue();
        var (record, order) = BrepConverter.ToRecordWithOrder(result!);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(record.Faces.Length).IsEqualTo(expected.Faces.Length);
        await Assert.That(record.Edges.Length).IsEqualTo(expected.Edges.Length);
        await Assert.That(record.Vertices.Length).IsEqualTo(expected.Vertices.Length);
        await Assert.That(order.Edges.Distinct().Count()).IsEqualTo(result!.Edges.Length);

        var nativeEdges = capture.GetProperty("edges");
        for (var i = 0; i < expected.Vertices.Length; i++)
            await AssertPoint(record.Vertices[i].Point, expected.Vertices[i].Point);
        for (var i = 0; i < expected.Edges.Length; i++)
        {
            var actual = record.Edges[i];
            var pinned = expected.Edges[i];
            await Assert.That(actual.StartVertex).IsEqualTo(pinned.StartVertex);
            await Assert.That(actual.EndVertex).IsEqualTo(pinned.EndVertex);
            // Read compact occurrences before the importer expands both sheet sides and reanchors them.
            var nativeUses = nativeEdges[i].GetProperty("uses").EnumerateArray().Select(use =>
                new EdgeUseReferenceRecord(use.GetProperty("face").GetInt32(), use.GetProperty("loop").GetInt32(),
                    use.GetProperty("position").GetInt32(), use.GetProperty("upper").GetBoolean()));
            await Assert.That(actual.Uses.GetValueOrDefault().SequenceEqual(nativeUses)).IsTrue().Because($"edge {i}");
            await Assert.That(actual.Start).IsEqualTo(pinned.Start);
            await Assert.That(actual.End).IsEqualTo(pinned.End);
            await Assert.That(actual.Curve.GetType()).IsEqualTo(pinned.Curve.GetType());
            await Assert.That(actual.NativeCarrier?.Kind).IsEqualTo(pinned.NativeCarrier?.Kind);
            if (pinned.Curve is SplineCurveRecord pinnedSpline && actual.Curve is SplineCurveRecord actualSpline)
            {
                await Assert.That(actualSpline.Degree).IsEqualTo(pinnedSpline.Degree);
                await Assert.That(actualSpline.Knots.SequenceEqual(pinnedSpline.Knots)).IsTrue().Because($"edge {i}");
                await Assert.That(actualSpline.Controls.Length).IsEqualTo(pinnedSpline.Controls.Length);
                for (var control = 0; control < actualSpline.Controls.Length; control++)
                    await AssertPoint(actualSpline.Controls[control], pinnedSpline.Controls[control]);
            }
            var observedCurve = CurveConverter.ToKernel(actual.Curve);
            var expectedCurve = CurveConverter.ToKernel(pinned.Curve);
            var interval = new ParameterInterval(actual.Start, actual.End);
            foreach (var fraction in new[] { 0d, .5, 1d })
            {
                var at = interval.Evaluate(fraction);
                await Assert.That(observedCurve.Evaluate(at).OffsetFrom(expectedCurve.Evaluate(at)).Length)
                    .IsLessThanOrEqualTo(1e-11);
            }
        }

        for (var i = 0; i < expected.Faces.Length; i++)
        {
            var actual = record.Faces[i];
            var pinned = expected.Faces[i];
            await Assert.That(actual.Plane is PlaneSurfaceRecord).IsTrue();
            var plane = (PlaneSurfaceRecord)actual.Plane!;
            var expectedPlane = (PlaneSurfaceRecord)pinned.Plane!;
            await AssertPoint(plane.Origin, expectedPlane.Origin);
            await AssertPoint(plane.AxisU, expectedPlane.AxisU);
            await AssertPoint(plane.AxisV, expectedPlane.AxisV);
            var domain = actual.ModeledDomain!.Value;
            var expectedDomain = pinned.ModeledDomain!.Value;
            await Assert.That(Math.Abs(domain.UStart - expectedDomain.UStart)).IsLessThanOrEqualTo(1e-11);
            await Assert.That(Math.Abs(domain.UEnd - expectedDomain.UEnd)).IsLessThanOrEqualTo(1e-11);
            await Assert.That(Math.Abs(domain.VStart - expectedDomain.VStart)).IsLessThanOrEqualTo(1e-11);
            await Assert.That(Math.Abs(domain.VEnd - expectedDomain.VEnd)).IsLessThanOrEqualTo(1e-11);
            await Assert.That(actual.Loops.Length).IsEqualTo(pinned.Loops.Length);
            for (var j = 0; j < actual.Loops.Length; j++)
            {
                var trims = record.Loops[actual.Loops[j]].Trims;
                var witnesses = expected.Loops[pinned.Loops[j]].Trims;
                await Assert.That(trims.Length).IsEqualTo(witnesses.Length);
                for (var k = 0; k < trims.Length; k++)
                {
                    await Assert.That(trims[k].Edge).IsEqualTo(witnesses[k].Edge);
                    await Assert.That(trims[k].IsReversed).IsEqualTo(witnesses[k].IsReversed);
                    var uv = (SplineCurve2dRecord)trims[k].ParameterCurve;
                    var expectedUv = (SplineCurve2dRecord)witnesses[k].ParameterCurve;
                    await Assert.That(uv.Degree).IsEqualTo(expectedUv.Degree);
                    await Assert.That(uv.Knots.SequenceEqual(expectedUv.Knots)).IsTrue();
                    await Assert.That(uv.Controls.Length).IsEqualTo(expectedUv.Controls.Length);
                    for (var pole = 0; pole < uv.Controls.Length; pole++)
                    {
                        var p = uv.Controls[pole];
                        var q = expectedUv.Controls[pole];
                        await Assert.That(new Vector2d(p.X - q.X, p.Y - q.Y).Length).IsLessThanOrEqualTo(1e-11);
                    }
                }
            }
        }
        await Assert.That(record.Regions.Length).IsEqualTo(1);
        await Assert.That(record.Shells.Length).IsEqualTo(1);
        var nativeSameSides = capture.GetProperty("shells")[0].GetProperty("faces").EnumerateArray().Select(face =>
            new FaceUseRecord(face.GetProperty("face").GetInt32(), !face.GetProperty("forward").GetBoolean()));
        await Assert.That(record.Shells[0].Faces.SequenceEqual(nativeSameSides)).IsTrue();
    }

    private static async Task AssertPoint(Coordinate3 observed, Coordinate3 expected)
    {
        var offset = new Vector3d(observed.X - expected.X, observed.Y - expected.Y, observed.Z - expected.Z);
        await Assert.That(offset.Length).IsLessThanOrEqualTo(1e-11);
    }
}
