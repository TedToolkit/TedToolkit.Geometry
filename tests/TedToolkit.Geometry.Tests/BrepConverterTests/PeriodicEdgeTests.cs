using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class PeriodicEdgeTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);

    [Test]
    public async Task Should_round_trip_and_query_shifted_conic_intervals()
    {
        var rust = await ReadRust();
        (string Name, CurveRecord Curve, double Start, double End, double XRadius)[] cases =
        [
            ("circle", new CircleRecord(default, X, Y, 2), -.75, .4, 2),
            ("ellipse", new EllipseRecord(default, X, Y, 3, 1.5), 2 * Math.Tau - .6, 2 * Math.Tau + .5, 3),
        ];
        foreach (var item in cases)
        {
            var first = rust[$"{item.Name}-0"];
            var last = rust[$"{item.Name}-4"];
            var record = Wire(item.Curve, item.Start, item.End, new(first[1], first[2], first[3]), new(last[1], last[2], last[3]));
            var json = JsonSerializer.Serialize(record);
            var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(json);
            var edge = body.GetEdge(new(0));
            await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(item.Start, item.End));
            await Assert.That(body.ClassifyEdgeParameter(new(0), item.Start).Vertex).IsEqualTo(new BrepVertexId(0));
            await Assert.That(body.ClassifyEdgeParameter(new(0), item.End).Vertex).IsEqualTo(new BrepVertexId(1));

            for (var i = 0; i < 5; i++)
            {
                var key = $"{item.Name}-{i}";
                var reference = rust[key];
                var jet = edge.Curve.EvaluateJet(reference[0], SplineKnotSide.Right);
                double[] observed = [reference[0], jet.Position.X, jet.Position.Y, jet.Position.Z,
                    jet.FirstDerivative.X, jet.FirstDerivative.Y, jet.FirstDerivative.Z];
                for (var j = 0; j < observed.Length; j++)
                {
                    await GeometryAssert.Close(observed[j], reference[j], key + " SolidCore");
                }
                await Assert.That(body.TryGetEdgeTangent(new(0), reference[0], out var tangent)).IsTrue();
                var speed = double.Hypot(reference[4], reference[5]);
                await GeometryAssert.Close(tangent.X, reference[4] / speed, key + " tangent X");
                await GeometryAssert.Close(tangent.Y, reference[5] / speed, key + " tangent Y");
            }

            var sample = rust[$"{item.Name}-2"];
            var target = new Point3d(sample[1], sample[2], sample[3]);
            var hit = body.ClosestPointOnEdge(new(0), target);
            await Assert.That(hit.HasValue).IsTrue();
            await GeometryAssert.Close(hit!.Value.EdgeParameter!.Value, sample[0], "unwrapped closest parameter");
            await GeometryAssert.Close(body.GetEdgeBounds(new(0), BrepBoundsMode.Tight).Max.X, item.XRadius, "seam extremum");

            var mesh = BrepTessellator.TessellateAll(record, 4);
            await Assert.That(mesh.EdgeVertices[0].Length).IsEqualTo(5);
            var middle = mesh.Vertices[mesh.EdgeVertices[0][2]];
            await GeometryAssert.Close(middle.X, target.X, "wire midpoint X");
            await GeometryAssert.Close(middle.Y, target.Y, "wire midpoint Y");

            var transformed = body.Scale(new(-2, 3, 1));
            var moved = BrepConverter.ToKernel(BrepConverter.ToRecord(transformed), validateTopology: true).GetEdge(new(0));
            await Assert.That(moved.Interval).IsEqualTo(edge.Interval);
            var image = moved.Curve.Evaluate(sample[0]);
            await GeometryAssert.Close(image.X, -2 * target.X, "reflected and scaled X");
            await GeometryAssert.Close(image.Y, 3 * target.Y, "reflected and scaled Y");
        }
    }

    [Test]
    public async Task Should_enforce_the_native_single_turn_limit()
    {
        var reference = (await ReadRust())["interval"];
        const double remote = 1000.25;
        (double Start, double End)[] ranges =
        [
            (-1, Math.Tau - 1), (remote, remote + Math.Tau), (remote, remote + Math.Tau + 5e-10),
            (remote, remote + Math.Tau + 2e-9), (0, 0), (0, Math.Tau + .01),
        ];
        var circle = new CircleRecord(default, X, Y, 2);
        for (var i = 0; i < ranges.Length; i++)
        {
            var (start, end) = ranges[i];
            var record = Wire(circle, start, end, new(2 * Math.Cos(start), 2 * Math.Sin(start), 0),
                new(2 * Math.Cos(end), 2 * Math.Sin(end), 0));
            if (reference[i] == 0)
            {
                Func<Brep> import = () => BrepConverter.ToKernel(record, validateTopology: true);
                await Assert.That(import).Throws<ArgumentException>();
                continue;
            }
            var body = BrepConverter.ToKernel(record, validateTopology: true);
            var bounds = body.GetEdgeBounds(new(0), BrepBoundsMode.Tight);
            await GeometryAssert.Close(bounds.Min.X, -2, "full-turn min X");
            await GeometryAssert.Close(bounds.Max.Y, 2, "full-turn max Y");
            await Assert.That(body.GetEdge(new(0)).Interval).IsEqualTo(new ParameterInterval(start, end));
        }
    }

    [Test]
    public async Task Should_validate_matching_edge_and_uv_intervals_at_native_roundoff()
    {
        var reference = (await ReadRust())["trim"];
        var source = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var edge = source.Edges[0];
        source = source with
        {
            Edges = source.Edges.SetItem(0, edge with
            {
                Start = 3, End = 5, CurveLabel = edge.Curve,
                Curve = new SplineCurveRecord(1, [new(-.5, 0, 0), new(1.5, 0, 0)], [2, 2, 6, 6], []),
            }),
        };
        (double Start, double End)[] intervals = [(3, 5), (3 + 4e-9, 5), (3 + 6e-9, 5), (3, 5 - 6e-9), (2, 6)];
        for (var i = 0; i < intervals.Length; i++)
        {
            var (a, b) = intervals[i];
            var record = WithTrim(source, new SplineCurve2dRecord(1, [new(0, 0), new(1, 0)], [a, a, b, b]));
            if (reference[i] == 1)
                record.ValidateTopology(requireMatchingTrimParameters: true);
            else
            {
                record.ValidateTopology();
                Action validate = () => record.ValidateTopology(requireMatchingTrimParameters: true);
                await Assert.That(validate).Throws<ArgumentException>();
            }
        }

        var support = new HomogeneousSplineCurve2dRecord(1, [new(new(-1, 0), 2), new(new(3, 0), 2)], [2, 2, 6, 6]);
        var window = WithTrim(source, support, new(3, 5));
        window.ValidateTopology(requireMatchingTrimParameters: true);
        await GeometryAssert.Close(BrepOperations.Measure(window).SurfaceArea, 1, "area with an authored UV window");
        Action outside = () => WithTrim(source, support, new(1, 5)).ValidateStructure();
        await Assert.That(outside).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_use_the_authored_nurbs_parameter_for_a_conic_arc_across_its_seam()
    {
        var reference = (await ReadRust())["form"];
        var h = Math.Sqrt(.5);
        Coordinate3 start = new(2 * h, -2 * h, 0), end = new(2 * h, 2 * h, 0);
        ImmutableArray<double> knots = [8, 8, 8, 11, 11, 11];
        var controls = new[] { new HomogeneousCoordinate3(start, 1), new(new(2, 0, 0), h), new(end, 1) };
        var form = new HomogeneousSplineCurveRecord(2, [.. controls], knots);
        var pcurve = new HomogeneousSplineCurve2dRecord(2,
            [.. controls.Select(control => new HomogeneousCoordinate2(new(control.Numerator.X, control.Numerator.Y), control.Weight))], knots);
        var chord = new SplineCurve2dRecord(1, [new(end.X, end.Y), new(start.X, start.Y)], [0, 0, 1, 1]);
        var record = new BrepRecord(BrepRecord.CurrentVersion, [new(start, null), new(end, null)],
            [
                new EdgeRecord(form, 8, 11, 0, 1, false, null) { CurveLabel = new CircleRecord(default, X, Y, 2) },
                new(new SegmentRecord(end, start), 0, 1, 1, 0, false, null),
            ],
            [new([new(0, null, false, pcurve), new(1, null, false, chord)])],
            [FaceRecord.FromPlane(new PlaneSurfaceRecord(default, X, Y), new(-3, -3, 3, 3), [0])],
            [new([new(0, false)], [])], [new(true, false, [new(0, false)])]);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record);
        var edge = body.GetEdge(new(0));
        await Assert.That(edge.Interval).IsEqualTo(new ParameterInterval(reference[0], reference[1]));
        var sample = edge.Curve.EvaluateJet(9.5, SplineKnotSide.Right);
        await GeometryAssert.Close(sample.Position.X, reference[3], "arc midpoint X");
        await GeometryAssert.Close(sample.Position.Y, reference[4], "arc midpoint Y");
        await GeometryAssert.Close(sample.FirstDerivative.X, reference[5], "arc derivative X");
        await GeometryAssert.Close(sample.FirstDerivative.Y, reference[6], "arc derivative Y");
        await GeometryAssert.Close(body.GetEdgeLength(new(0), 1e-11), Math.PI, "quarter-circle length");
        var area = body.GetSurfaceArea(relativeTolerance: 1e-10);
        await GeometryAssert.Close(area, Math.PI - 2, "circular segment area");
        await GeometryAssert.Close(area, reference[2], "SolidCore circular segment area");
        await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body))).IsEqualTo(JsonSerializer.Serialize(record));

        var outside = record with { Edges = record.Edges.SetItem(0, record.Edges[0] with { End = 12 }) };
        Action validate = outside.ValidateStructure;
        await Assert.That(validate).Throws<ArgumentException>();
    }

    private static BrepRecord WithTrim(BrepRecord source, UvCurveRecord curve, TrimIntervalRecord? interval = null)
    {
        var loop = source.Loops[0];
        var trim = loop.Trims[0] with { ParameterCurve = curve, ParameterInterval = interval };
        return source with { Loops = [loop with { Trims = loop.Trims.SetItem(0, trim) }] };
    }

    private static BrepRecord Wire(CurveRecord curve, double start, double end, Coordinate3 a, Coordinate3 b) =>
        new(BrepRecord.CurrentVersion, [new(a, null), new(b, null)], [new(curve, start, end, 0, 1, false, null)],
            [], [], [new([], [0])], [new(true, false, [new(0, false)])]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadRust() =>
        SolidCoreReference.ReadObservations("periodic_edges", "TEDTOOLKIT_PERIODIC_EDGES_SOLIDCORE_REFERENCE");
}
