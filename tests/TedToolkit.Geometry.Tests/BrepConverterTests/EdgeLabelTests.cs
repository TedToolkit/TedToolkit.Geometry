using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class EdgeLabelTests
{
    [Test]
    public async Task Should_evaluate_labeled_edges_and_trims_in_the_authored_spline_parameter()
    {
        var rust = await SolidCoreReference.ReadObservations("edge_labels", "TEDTOOLKIT_EDGE_LABELS_SOLIDCORE_REFERENCE");
        await Assert.That(rust["line-wide-pcurve"].Single()).IsEqualTo(1);
        (string Name, BrepRecord Record, Type Label, double Area)[] cases =
        [
            ("line", Line(), typeof(LineSegment3d), 1),
            ("circle", Disk(2, 2), typeof(Circle3d), 4 * Math.PI),
            ("ellipse", Disk(3, 1.5), typeof(Ellipse3d), 4.5 * Math.PI),
        ];
        foreach (var item in cases)
        {
            var json = JsonSerializer.Serialize(item.Record);
            var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!);
            await Assert.That(JsonSerializer.Serialize(BrepConverter.ToRecord(body.Copy()))).IsEqualTo(json);
            var edge = body.GetEdge(new(0));
            await Assert.That(edge.CurveLabel!.GetType()).IsEqualTo(item.Label);
            await Assert.That(edge.Interval.Max > edge.CurveLabel.DomainEnd).IsTrue();
            var exchange = rust[$"{item.Name}-exchange"];
            var conic = item.Name != "line" ? 1 : 0;
            await Assert.That(exchange.AsSpan().SequenceEqual(new[] { conic, conic, edge.Interval.Min, edge.Interval.Max })).IsTrue();
            var face = body.GetFace(new(0));
            var trim = body.GetLoopTrim(new(new(0), false), face.Loops[0], 0);
            for (var i = 0; i < 5; i++)
            {
                var key = $"{item.Name}-{i}";
                var observation = rust[key];
                var t = observation[0];
                var jet = edge.Curve.EvaluateJet(t, SplineKnotSide.Right);
                var (uv, derivative) = trim.UvCurve!.EvaluateWithDerivative(t);
                double[] actual = [t, jet.Position.X, jet.Position.Y, jet.Position.Z,
                    jet.FirstDerivative.X, jet.FirstDerivative.Y, jet.FirstDerivative.Z, uv.X, uv.Y, derivative.X, derivative.Y];
                for (var index = 0; index < actual.Length; index++)
                    await GeometryAssert.Close(actual[index], observation[index], key + " SolidCore");

                var point = face.Surface.Evaluate(uv.X, uv.Y);
                await GeometryAssert.Close(Distance(point, jet.Position), 0, key + " pcurve lifts to the spatial edge");
                var fraction = (t - edge.Interval.Min) / edge.Interval.Length;
                var sampled = body.EvaluateParameterTrim(trim, fraction);
                await GeometryAssert.Close(double.Hypot(uv.X - sampled.X, uv.Y - sampled.Y), 0, key + " normalized trim");
            }
            var measured = BrepOperations.Measure(item.Record).SurfaceArea;
            await Assert.That(Math.Abs(measured - item.Area)).IsLessThanOrEqualTo(1e-6);
            var mesh = rust[$"{item.Name}-mesh"];
            await Assert.That(Math.Abs(mesh[5] - measured)).IsLessThanOrEqualTo(.005 * measured);
        }

        await GeometryAssert.Close(BrepConverter.ToKernel(Line()).GetEdgeLength(new(0)), 1, "restricted line length");
        var circleLength = BrepConverter.ToKernel(Disk(2, 2)).GetEdgeLength(new(0), 1e-11);
        await GeometryAssert.Close(circleLength, 4 * Math.PI, "closed circle length");
    }

    [Test]
    public async Task Should_mesh_a_shared_edge_with_restricted_affine_supports()
    {
        var original = BrepConverter.ToRecord(BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4));
        var edge = original.Edges[0];
        var segment = (SegmentRecord)edge.Curve;
        var bounded = edge with
        {
            CurveLabel = segment,
            Curve = new SplineCurveRecord(1, [Extend(segment.Start, segment.End), Extend(segment.End, segment.Start)], [1, 1, 4, 4], []),
            Start = 2,
            End = 3,
        };
        var changed = original with
        {
            Edges = original.Edges.SetItem(0, bounded),
            Loops = [.. original.Loops.Select(loop => loop with
            {
                Trims = [.. loop.Trims.Select(trim => trim.Edge == 0 ? Restrict(trim) : trim)],
            })],
        };
        var measures = BrepOperations.Measure(changed);
        await GeometryAssert.Close(measures.SurfaceArea, 52, "box area");
        await GeometryAssert.Close(measures.Volume, 24, "box volume");
        var expected = BrepTessellator.Tessellate(original);
        var actual = BrepTessellator.Tessellate(changed);
        await Assert.That(actual.EdgeVertices[0].Length).IsEqualTo(2);
        await Assert.That(actual.Vertices.AsSpan().SequenceEqual(expected.Vertices.AsSpan())).IsTrue();
        await Assert.That(actual.Triangles.AsSpan().SequenceEqual(expected.Triangles.AsSpan())).IsTrue();

        static Coordinate3 Extend(Coordinate3 a, Coordinate3 b) => new(2 * a.X - b.X, 2 * a.Y - b.Y, 2 * a.Z - b.Z);

        static TrimRecord Restrict(TrimRecord trim)
        {
            var segment = (SegmentRecord)trim.ParameterCurve;
            var (start, end) = (Extend(segment.Start, segment.End), Extend(segment.End, segment.Start));
            return trim with
            {
                ParameterCurve = new SplineCurve2dRecord(1, [new(start.X, start.Y), new(end.X, end.Y)], [1, 1, 4, 4]),
                ParameterInterval = new(2, 3),
            };
        }
    }

    [Test]
    public async Task Should_validate_a_label_and_its_form_before_constructing_an_edge()
    {
        var rust = await SolidCoreReference.ReadObservations("edge_labels", "TEDTOOLKIT_EDGE_LABELS_SOLIDCORE_REFERENCE");
        (string Name, BrepRecord Record)[] cases = [("line", Line()), ("circle", Disk(2, 2)), ("ellipse", Disk(3, 1.5))];
        foreach (var item in cases)
        {
            var edge = item.Record.Edges[0];
            EdgeRecord[] invalid =
            [
                edge with { Start = -1 },
                edge with { Curve = new SegmentRecord(default, new(1, 0, 0)) },
                edge with { CurveLabel = edge.Curve },
            ];
            for (var i = 0; i < invalid.Length; i++)
            {
                await Assert.That(rust[$"{item.Name}-invalid"][i]).IsEqualTo(1);
                await AssertRejected(item.Record, invalid[i]);
            }
        }
        var ellipse = Disk(3, 1.5);
        var spatial = (HomogeneousSplineCurveRecord)ellipse.Edges[0].Curve;
        var zeroWeight = spatial with { Controls = spatial.Controls.SetItem(1, spatial.Controls[1] with { Weight = 0 }) };
        await AssertRejected(ellipse, ellipse.Edges[0] with { Curve = zeroWeight });

        var line = Line();
        var loop = line.Loops[0];
        var invalidTrim = loop.Trims[0] with { ParameterInterval = new(1, 5) };
        Func<Brep> import = () => BrepConverter.ToKernel(line with { Loops = [loop with { Trims = loop.Trims.SetItem(0, invalidTrim) }] });
        await Assert.That(import).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_map_named_conic_geometry_without_rephasing_the_edge_parameter()
    {
        var circle = BrepConverter.ToKernel(Disk(2, 2));
        var scaled = circle.Scale(new(-2, 2, 2)).GetEdge(new(0));
        await Assert.That(scaled.CurveLabel is Circle3d { Radius: 4 }).IsTrue();
        var transform = new Transform3d(new(3, 4, 5), new(-2, 0, 0), new(1, 1, 0), new(0, 0, 1));
        foreach (var body in new[] { circle, BrepConverter.ToKernel(Disk(3, 1.5)) })
        {
            var source = body.GetEdge(new(0));
            var mapped = body.Transform(transform);
            var restored = BrepConverter.ToKernel(BrepConverter.ToRecord(mapped));
            var edge = restored.GetEdge(new(0));
            await Assert.That(edge.Interval).IsEqualTo(source.Interval);
            await Assert.That(edge.CurveLabel is Ellipse3d).IsTrue();
            var ellipse = (Ellipse3d)edge.CurveLabel!;
            foreach (var t in new[] { 2d, 3.6, 6, 8.4, 10 })
            {
                var point = edge.Curve.Evaluate(t);
                await GeometryAssert.Close(Distance(point, transform.Transform(source.Curve.Evaluate(t))), 0, "mapped spline point");
                var local = ellipse.Frame.ToLocal(point);
                var u = local.X / ellipse.XRadius;
                var v = local.Y / ellipse.YRadius;
                await GeometryAssert.Close(u * u + v * v, 1, "point on mapped ellipse label");
                await GeometryAssert.Close(local.Z, 0, "mapped ellipse plane");
            }
        }
    }

    private static BrepRecord Line()
    {
        var record = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1));
        var edge = record.Edges[0];
        var loop = record.Loops[0];
        var trim = loop.Trims[0] with
        {
            ParameterCurve = new SplineCurve2dRecord(1, [new(-.5, 0), new(1.5, 0)], [2, 2, 6, 6]),
            ParameterInterval = new(3, 5),
        };
        return record with
        {
            Edges = record.Edges.SetItem(0, edge with
            {
                CurveLabel = edge.Curve,
                Curve = new SplineCurveRecord(1, [new(-.5, 0, 0), new(1.5, 0, 0)], [2, 2, 6, 6], []),
                Start = 3,
                End = 5,
            }),
            Loops = [loop with { Trims = loop.Trims.SetItem(0, trim) }],
        };
    }

    private static BrepRecord Disk(double x, double y)
    {
        var circle = x == y;
        var source = BrepConverter.ToRecord(BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, x));
        Coordinate3 center = default, axisU = new(1, 0, 0), axisV = new(0, 1, 0);
        CurveRecord label = circle ? new CircleRecord(center, axisU, axisV, x) : new EllipseRecord(center, axisU, axisV, x, y);
        ImmutableArray<double> knots = [2, 2, 2, 4, 4, 6, 6, 8, 8, 10, 10, 10];
        Coordinate2[] points = [new(x, 0), new(x, y), new(0, y), new(-x, y), new(-x, 0), new(-x, -y), new(0, -y), new(x, -y), new(x, 0)];
        var weights = points.Select((_, index) => index % 2 == 0 ? 1 : Math.Sqrt(.5)).ToImmutableArray();
        var weightedPoints = points.Select((point, index) => new HomogeneousCoordinate2(
            new(point.X * weights[index], point.Y * weights[index]), weights[index])).ToImmutableArray();
        CurveRecord form = circle
            ? new SplineCurveRecord(2, [.. points.Select(point => new Coordinate3(point.X, point.Y, 0))], knots, weights)
            : new HomogeneousSplineCurveRecord(2, [.. weightedPoints.Select(point =>
                new HomogeneousCoordinate3(new(point.Numerator.X, point.Numerator.Y, 0), point.Weight))], knots);
        return source with
        {
            Edges = [source.Edges[0] with { Curve = form, CurveLabel = label, Start = 2, End = 10 }],
            Loops = [new([new(0, null, false, new HomogeneousSplineCurve2dRecord(2, weightedPoints, knots))])],
            Faces = [FaceRecord.FromPlane(new PlaneSurfaceRecord(center, axisU, axisV), new(-4, -4, 4, 4), [0])],
        };
    }

    private static async Task AssertRejected(BrepRecord record, EdgeRecord edge)
    {
        Func<Brep> import = () => BrepConverter.ToKernel(record with { Edges = record.Edges.SetItem(0, edge) });
        await Assert.That(import).Throws<ArgumentException>();
    }

    private static double Distance(Point3d a, Point3d b) => double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
