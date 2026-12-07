using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using static TedToolkit.Geometry.Record.Step.StepParameter;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepSweptFaceWriterTests
{
    private static readonly Bounds2d SourceDomain = new(0, 0, Math.PI / 2, 1);

    [Test]
    [Arguments(false, false, false)]
    [Arguments(false, true, false)]
    [Arguments(false, true, true)]
    [Arguments(true, false, false)]
    [Arguments(true, true, false)]
    public async Task Should_preserve_the_sweep_support_and_lift_its_authored_trims(bool extrusion, bool swapped, bool reflected)
    {
        var native = await SolidCoreReference.ReadObservations("step_voids", "TEDTOOLKIT_STEP_VOIDS_SOLIDCORE_REFERENCE");
        var row = native[extrusion ? "export-model-sweep-extrusion" : "export-model-sweep-revolution"];
        var placement = reflected ? new Transform3d(default, new(1, 0, 0), new(0, -1, 0), new(0, 0, 1)) : Transform3d.Identity;
        var body = extrusion ? ExtrudedSheet(swapped) : RevolvedSheet(swapped, placement);
        var source = BrepConverter.ToRecord(body);
        var stored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(source))!;
        var record = BrepConverter.ToRecord(BrepConverter.ToKernel(stored));
        var (items, exchange) = Write(record);
        var face = exchange.Entities[items.Faces.Single()];
        var supportId = Referenced(face.Parameters[2]);
        var kind = exchange.Entities[supportId].Name switch { "SURFACE_OF_REVOLUTION" => 1d, "SURFACE_OF_LINEAR_EXTRUSION" => 2d, _ => 0d };
        await Assert.That(kind).IsEqualTo(row[0]);
        await Assert.That(face.Parameters[3].AsBoolean()).IsEqualTo(!(swapped ^ reflected));

        var reader = new StepGeometryReader(exchange);
        var samples = new List<Point2d>();
        var count = 0;
        foreach (var entity in exchange.Entities.Values.Where(entity => entity.Name == "EDGE_CURVE"))
        {
            var edge = reader.ReadEdge(entity.Id);
            var spatial = (StepSurfaceCurve)reader.ReadCurve(Referenced(entity.Parameters[3]));
            var trim = spatial.Associations.OfType<StepParameterCurve>().Single();
            await Assert.That(trim.SurfaceId).IsEqualTo(supportId);
            await Assert.That(trim.DomainStart).IsEqualTo(0);
            await Assert.That(trim.DomainEnd).IsEqualTo(64);
            count++;
            for (var i = 0; i <= 64; i++)
            {
                samples.Add(trim.Evaluate(i));
                var t = edge.Interval.Evaluate(i / 64d);
                await Assert.That(trim.EvaluateOnSurface(i).OffsetFrom(edge.Curve.Evaluate(t)).Length).IsEqualTo(0).Within(1e-9);
            }
        }
        await Assert.That((double)count).IsEqualTo(row[1]);
        await Assert.That((double)samples.Count).IsEqualTo(row[2]);
        await Assert.That(samples.Max(p => p.X) - samples.Min(p => p.X)).IsEqualTo(row[3]).Within(1e-10);
        await Assert.That(samples.Max(p => p.Y) - samples.Min(p => p.Y)).IsEqualTo(row[4]).Within(1e-10);

        var restored = reader.ReadSurfaceModel(items.SurfaceModel!.Value).Single();
        restored.ValidateTopology();
        await Assert.That(BrepOperations.Measure(restored, 1e-9).SurfaceArea).IsEqualTo(100 * Math.PI).Within(1e-6);
    }

    [Test]
    public async Task Should_keep_the_spline_when_a_swept_definition_cannot_be_used()
    {
        var extrusion = BrepConverter.ToRecord(ExtrudedSheet(false));
        var original = extrusion.Faces.Single();
        var badLabel = ((LinearExtrusionSurfaceRecord)original.SurfaceLabel!) with { TranslationPerUnit = new(0, 0, 21) };
        var wrongSweep = extrusion with { Faces = [original with { SurfaceLabel = badLabel }] };
        var shear = new Transform3d(default, new(1, 0, 0), new(.25, 1, 0), new(0, 0, 1));
        var shearedRevolution = BrepConverter.ToRecord(RevolvedSheet(false, shear));
        foreach (var source in new[] { wrongSweep, shearedRevolution })
        {
            var (items, exchange) = Write(source);
            var id = Referenced(exchange.Entities[items.Faces.Single()].Parameters[2]);
            await Assert.That(new StepGeometryReader(exchange).ReadSurface(id)).IsTypeOf<BSplineSurface>();
            await Assert.That(exchange.Entities.Values.Count(entity => entity.Name == "PCURVE")).IsEqualTo(4);
        }
    }

    private static Brep ExtrudedSheet(bool swapped)
    {
        var extrusion = new LinearExtrusionSurface3d(new Circle3d(Frame3d.Identity, 10), new(0, 0, 20));
        var form = extrusion.ToMappedSplineForm(SourceDomain, swapped);
        return BrepPrimitives.CreateRectangularSplineSheet(form.Spline, form.FaceLabel);
    }

    private static Brep RevolvedSheet(bool swapped, Transform3d placement)
    {
        var profile = new LineSegment3d(new(10, 0, 0), new(10, 0, 20));
        var label = new RevolutionFaceLabel(new(profile, default, new(0, 0, 1), placement, swapped));
        var form = SurfaceSplineForm.Create(label, swapped ? new(SourceDomain.V, SourceDomain.U) : SourceDomain);
        return BrepPrimitives.CreateRectangularSplineSheet(form.Spline, label);
    }

    private static (StepBrepItems Items, StepExchange Exchange) Write(BrepRecord source)
    {
        var writer = new StepPart21Writer();
        var items = new StepGeometryWriter(writer).AddBrep(source);
        return (items, StepPart21.Parse(writer.WriteFile("swept-face.stp", "AUTOMOTIVE_DESIGN")));
    }

    private static ulong Referenced(StepParameter parameter) => ((Reference)parameter).Id;
}
