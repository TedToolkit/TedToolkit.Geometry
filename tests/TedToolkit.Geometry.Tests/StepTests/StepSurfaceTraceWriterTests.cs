using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSurfaceTraceWriterTests
{
    [Test]
    public async Task Should_fit_the_modeled_edge_interval_and_preserve_its_authored_trim()
    {
        var observations = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        var native = observations["export-model-surface-trace"];
        var a = ReadPoint(native, 4);
        var b = ReadPoint(native, native.Length - 3);
        var sheet = StepPart21.Parse(File.ReadAllText(Path.Combine(AppContext.BaseDirectory, "Reference", "step_faceted.stp")));
        var source = new StepGeometryReader(sheet).ReadPlanarFace(89);
        var index = Enumerable.Range(0, source.Edges.Length).Single(i =>
            Vertex(source.Edges[i].StartVertex) == a && Vertex(source.Edges[i].EndVertex) == b);
        var d = b.OffsetFrom(a);
        double[] supportKnots = [-1, -1, 2, 2];
        var net = from u in new[] { -1d, 2d } from v in new[] { -1d, 2d }
            select a.Along(d, u).Along(new(0, 0, 1), u - v);
        var surface = BSplineSurface.CreateUnclamped(1, 1, net.ToArray(), supportKnots, supportKnots);
        var uv = BSplineCurve.FromControlNet(2, [new(-.3125, -.3125, 0), new(.1875, .1875, 0), new(1.6875, 1.6875, 0)],
            [0, 0, 0, 1, 1, 1]);
        var trace = new CurveOnSurface(surface, uv);
        var curve = CurveConverter.ToRecord(trace);
        var record = source with
        {
            Edges = source.Edges.SetItem(index, source.Edges[index] with
            {
                Curve = curve, Start = .25, End = .75, Tolerance = 2e-6,
            }),
            Loops = [..source.Loops.Select(loop => loop with
            {
                Trims = [..loop.Trims.Select(trim => trim.Edge == index ? Reparameterize(trim) : trim)],
            })],
        };
        var writer = new StepPart21Writer();
        var items = new StepGeometryWriter(writer).AddBrep(record);
        var exchange = StepPart21.Parse(writer.WriteFile("trace.stp", "AUTOMOTIVE_DESIGN"));
        var reader = new StepGeometryReader(exchange);
        var edge = exchange.Entities.Values.Where(entity => entity.Name == "EDGE_CURVE").Select(entity => reader.ReadEdge(entity.Id))
            .Single(edge => edge.Start.Point == a && edge.End.Point == b);
        await Assert.That(edge.Curve).IsTypeOf<BSplineCurve>();
        await Assert.That(edge.Interval.Min).IsEqualTo(native[0]).Within(1e-10);
        await Assert.That(edge.Interval.Max).IsEqualTo(native[1]).Within(1e-10);
        await Assert.That(edge.Curve.DomainStart).IsEqualTo(native[2]);
        await Assert.That(edge.Curve.DomainEnd).IsEqualTo(native[3]);
        var associatedId = ((StepParameter.Reference)exchange.Entities[edge.Id].Parameters[3]).Id;
        var parameter = ((StepSurfaceCurve)reader.ReadCurve(associatedId)).Associations.OfType<StepParameterCurve>().Single();
        for (var i = 0; i <= 8; i++)
        {
            var t = .25 + i / 16d;
            var point = edge.Curve.Evaluate(t);
            await Assert.That(point.OffsetFrom(ReadPoint(native, 4 + 3 * i)).Length).IsEqualTo(0).Within(1e-8);
            await Assert.That(point.OffsetFrom(parameter.EvaluateOnSurface(t)).Length).IsEqualTo(0).Within(1e-8);
        }
        reader.ReadSurfaceModel(items.SurfaceModel!.Value).Single().ValidateTopology();

        Point3d Vertex(int? i)
        {
            var point = source.Vertices[i!.Value].Point;
            return new(point.X, point.Y, point.Z);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_round_trip_the_exact_trace_record_and_fit_curved_step_geometry(bool asProfile)
    {
        double[] knots = [0, 0, 1, 1];
        var surface = BSplineSurface.CreateUnclamped(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)], knots, knots);
        var uv = BSplineCurve.FromControlNet(2, [new(0, .2, 0), new(.25, .7, 0), new(1, .8, 0)], [0, 0, 0, 1, 1, 1]);
        var source = new CurveOnSurface(surface, uv);
        var data = JsonSerializer.Serialize(CurveConverter.ToRecord(source));
        var record = JsonSerializer.Deserialize<CurveRecord>(data)!;
        await Assert.That(record).IsTypeOf<CurveOnSurfaceRecord>();
        var trace = (CurveOnSurface)CurveConverter.ToKernel(record);

        var writer = new StepPart21Writer();
        var geometry = new StepGeometryWriter(writer);
        var displacement = new Vector3d(0, 0, 3);
        var swept = new LinearExtrusionSurface3d(trace, displacement);
        var sweptData = JsonSerializer.Serialize(SurfaceConverter.ToRecord(swept));
        var sweptRecord = JsonSerializer.Deserialize<SurfaceRecord>(sweptData)!;
        var extrusion = SurfaceConverter.ToKernel(sweptRecord);
        var id = asProfile ? geometry.AddSurface(extrusion) : geometry.AddCurve(trace);
        var reader = new StepGeometryReader(StepPart21.Parse(writer.WriteFile("trace.stp", "AUTOMOTIVE_DESIGN")));
        var fitted = asProfile ? ((LinearExtrusionSurface3d)reader.ReadSurface(id)).Profile : reader.ReadCurve(id);
        await Assert.That(fitted).IsTypeOf<BSplineCurve>();
        for (var i = 0; i <= 128; i++)
        {
            var t = i / 128d;
            var expected = source.EvaluateWithDerivative(t);
            await Assert.That(trace.EvaluateWithDerivative(t)).IsEqualTo(expected);
            await Assert.That(fitted.Evaluate(t).OffsetFrom(expected.Point).Length).IsEqualTo(0).Within(1e-5);
            if (asProfile)
            {
                await Assert.That(extrusion.EvaluateWithDerivatives(t, -.25)).IsEqualTo(swept.EvaluateWithDerivatives(t, -.25));
                await Assert.That(reader.ReadSurface(id).Evaluate(t, -.25).OffsetFrom(swept.Evaluate(t, -.25)).Length)
                    .IsEqualTo(0).Within(1e-5);
            }
        }
    }

    private static Point3d ReadPoint(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);

    private static TrimRecord Reparameterize(TrimRecord trim)
    {
        var curve = trim.ParameterCurve is UvCurveRecord uv ? (ICurve3d)UvCurveConverter.ReadCurve(uv)
            : BrepConverter.ReadCurve(trim.ParameterCurve);
        var a = curve.Evaluate(trim.ParameterInterval?.Start ?? curve.DomainStart);
        var b = curve.Evaluate(trim.ParameterInterval?.End ?? curve.DomainEnd);
        var c = a.Along(b.OffsetFrom(a), .375);
        return trim with
        {
            ParameterCurve = new SplineCurve2dRecord(2, [new(a.X, a.Y), new(c.X, c.Y), new(b.X, b.Y)], [.25, .25, .25, .75, .75, .75]),
            ParameterInterval = null,
        };
    }
}
