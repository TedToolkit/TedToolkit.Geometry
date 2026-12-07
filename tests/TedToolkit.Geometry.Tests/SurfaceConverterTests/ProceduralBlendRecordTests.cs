using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepPrimitivesTests;
using TedToolkit.Geometry.Tests.BSplineSurfaceTests;

namespace TedToolkit.Geometry.Tests.SurfaceConverterTests;

internal sealed class ProceduralBlendRecordTests
{
    private static readonly ProceduralBlendParameterMap Map = new(new(.75, .875), new(-.5, -.75), SwapAxes: true);
    private const double Bound = 16;

    [Test]
    [Arguments(0, false, "angle")]
    [Arguments(1, false, "law-knot")]
    [Arguments(1, true, "law")]
    [Arguments(2, false, "equal-area")]
    [Arguments(3, false, "equal-area")]
    [Arguments(4, false, "equal-area")]
    [Arguments(4, true, "fixed")]
    public async Task Should_rebuild_a_mapped_definition_and_its_form_like_solidcore(int order, bool cylinder, string mode)
    {
        var definition = CreateDefinition(order, cylinder, mode);
        var definitionJson = JsonSerializer.Serialize(SurfaceConverter.ToRecord(definition));
        var loadedDefinition = (ProceduralBlendDefinition3d)ReadJson(definitionJson);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(loadedDefinition))).IsEqualTo(definitionJson);
        await Assert.That(loadedDefinition.EvaluateWithDerivatives(.37, .42)).IsEqualTo(definition.EvaluateWithDerivatives(.37, .42));

        var source = new ProceduralBlendSurface3d(definition, CreateForm(), Bound, Map);
        var json = JsonSerializer.Serialize(SurfaceConverter.ToRecord(source));
        var restored = (ProceduralBlendSurface3d)ReadJson(json);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToRecord(restored))).IsEqualTo(json);
        await Assert.That(restored.ParameterMap).IsEqualTo(Map);
        await Assert.That(restored.Domain).IsEqualTo(new Bounds2d(0, 0, 1, 1));
        await Assert.That(restored.FormDeviationBound).IsEqualTo(Bound);
        await Assert.That(restored.Definition.GetType()).IsEqualTo(definition.GetType());

        var native = await SolidCoreReference.ReadObservations("high_order_rounds", "TEDTOOLKIT_HIGH_ORDER_ROUNDS_SOLIDCORE_REFERENCE");
        var row = native[$"record-{order}-{(cylinder ? "cylinder" : "graph")}-{mode}"];
        for (var i = 0; i < row.Length; i += 15)
        {
            var u = row[i];
            var v = row[i + 1];
            var side = row[i + 2] == 1 ? SplineKnotSide.Right : SplineKnotSide.Left;
            var (point, du, dv) = restored.EvaluateWithDerivatives(u, v, side);
            await Assert.That(point.OffsetFrom(new(row[i + 3], row[i + 4], row[i + 5])).Length).IsLessThan(1e-10);
            await Assert.That(du.Subtract(new(row[i + 6], row[i + 7], row[i + 8])).Length).IsLessThan(1e-9);
            await Assert.That(dv.Subtract(new(row[i + 9], row[i + 10], row[i + 11])).Length).IsLessThan(1e-9);
            await Assert.That(point.OffsetFrom(restored.Evaluate(u, v, side)).Length).IsLessThan(1e-12);
            var formPoint = restored.NurbsForm.Evaluate(u, v);
            await Assert.That(formPoint.OffsetFrom(new(row[i + 12], row[i + 13], row[i + 14])).Length).IsLessThan(1e-12);
            await Assert.That(formPoint.OffsetFrom(point).Length).IsLessThan(Bound);
        }
    }

    [Test]
    public async Task Should_select_the_in_domain_limit_when_a_mapped_form_ends_at_a_law_knot()
    {
        var definition = CreateDefinition(1, false, "law-knot");
        var blend = new ProceduralBlendSurface3d(definition, CreateForm(vStart: .5), Bound, Map);
        var restored = (ProceduralBlendSurface3d)SurfaceConverter.ToKernel(SurfaceConverter.ToRecord(blend));
        const double u = .5;
        const double v = .5;
        var parameters = Map.ToDefinition(u, v);
        var expected = definition.EvaluateWithDerivatives(parameters.X, parameters.Y, SplineKnotSide.Left);
        var other = definition.Evaluate(parameters.X, parameters.Y, SplineKnotSide.Right);
        await Assert.That(expected.Point.OffsetFrom(other).Length).IsGreaterThan(1e-3);
        foreach (var side in new[] { SplineKnotSide.Left, SplineKnotSide.Right })
        {
            var (point, du, dv) = restored.EvaluateWithDerivatives(u, v, side);
            await Assert.That(point).IsEqualTo(expected.Point);
            await Assert.That(du).IsEqualTo(expected.DerivativeV.Scale(-.75));
            await Assert.That(dv).IsEqualTo(expected.DerivativeU.Scale(-.5));
        }
    }

    [Test]
    public async Task Should_refuse_a_singular_chart_an_outside_chart_and_inconsistent_section_data()
    {
        var definition = CreateDefinition(1, true, "law");
        var source = new ProceduralBlendSurface3d(definition, CreateForm(), Bound);
        var record = (ProceduralBlendSurfaceRecord)SurfaceConverter.ToRecord(source);
        await Assert.That(() => SurfaceConverter.ToKernel(record with { FormDeviationBound = 0 })).Throws<ArgumentException>();
        var singular = record.Map with { Scale = new(0, 1) };
        await Assert.That(() => SurfaceConverter.ToKernel(record with { Map = singular })).Throws<ArgumentException>();
        var outside = record.Map with { Offset = new(.1, 0) };
        await Assert.That(() => SurfaceConverter.ToKernel(record with { Map = outside })).Throws<ArgumentException>();
        var higherWithLaw = record.Definition with { SectionOrder = 4 };
        await Assert.That(() => SurfaceConverter.ToKernel(higherWithLaw)).Throws<ArgumentException>();
        var noSeed = record.Definition with { Second = record.Definition.Second with { Seed = null! } };
        await Assert.That(() => SurfaceConverter.ToKernel(noSeed)).Throws<ArgumentException>();

        var chamfer = (ProceduralBlendDefinitionRecord)SurfaceConverter.ToRecord(CreateDefinition(0, false, "angle"));
        var mismatched = chamfer with { First = chamfer.First with { SignedOffset = 1.1 * chamfer.First.SignedOffset } };
        await Assert.That(() => SurfaceConverter.ToKernel(mismatched)).Throws<ArgumentException>();
        var rounded = chamfer with { First = chamfer.First with { SignedOffset = Math.BitIncrement(chamfer.First.SignedOffset) } };
        var rebuilt = (ChamferSurface3d)SurfaceConverter.ToKernel(rounded);
        await Assert.That(rebuilt.First.SignedOffset).IsEqualTo(rounded.First.SignedOffset);
    }

    [Test]
    public async Task Should_restore_and_recertify_a_spherical_support_without_changing_its_chart()
    {
        var sphere = BallPatchSurfaceTests.CreatePatch();
        var plane = new PlanarSurface3d(new(0, 0, 3.8), new(1, 0, 0), new(0, 1, 0));
        var leader = new LineSegment3d(new(3, 2.4, 4.2), new(3, 3.1, 4.2));
        var firstSeed = new BSplineCurve2d(1, [new(.15, .34), new(.34, .34)], [0, 0, 1, 1]);
        var secondSeed = new BSplineCurve2d(1, [new(3, 2.4), new(2.8, 3.1)], [0, 0, 1, 1]);
        var round = ExactRoundBuilder.CreateCircularRoundSurface(new(sphere, .4), new(plane, .4), leader, firstSeed, secondSeed);
        var record = (ProceduralBlendDefinitionRecord)SurfaceConverter.ToRecord(round);
        var restored = (CircularRoundSurface3d)ReadJson(JsonSerializer.Serialize<SurfaceRecord>(record));
        var rebuiltSphere = (BallPatchSurface3d)restored.First.Surface;
        await Assert.That(rebuiltSphere.Label).IsEqualTo(sphere.Label);
        await Assert.That(rebuiltSphere.Evaluate(.23, .57)).IsEqualTo(sphere.Evaluate(.23, .57));
        await Assert.That(restored.EvaluateWithDerivatives(.37, .42)).IsEqualTo(round.EvaluateWithDerivatives(.37, .42));
        var foot = restored.Evaluate(.37, 0);
        var farFoot = restored.Evaluate(.37, 1);
        await Assert.That(foot.OffsetFrom(sphere.Label.Center).Length).IsEqualTo(sphere.Label.Radius).Within(1e-12);
        await Assert.That(farFoot.Z).IsEqualTo(3.8).Within(1e-12);

        var wrongSphere = record.First.BallPatch! with { Radius = sphere.Label.Radius + .01 };
        var invalid = record with { First = record.First with { BallPatch = wrongSphere } };
        await Assert.That(() => SurfaceConverter.ToKernel(invalid)).Throws<ArgumentException>();
    }

    private static ProceduralBlendDefinition3d CreateDefinition(int order, bool cylinder, string mode)
    {
        var fixture = HighOrderRoundDefinitionTests.CreateMovingDefinition(Math.Max(2, order), cylinder, mode == "equal-area");
        return order switch
        {
            0 => ExactRoundBuilder.CreateChamferSurface(fixture.First.Surface, fixture.Second.Surface, fixture.Leader,
                fixture.FirstSeed, fixture.SecondSeed, ChamferDefinitionTests.ReadSizes(mode)),
            1 => ExactRoundBuilder.CreateCircularRoundSurface(fixture.First, fixture.Second, fixture.Leader,
                fixture.FirstSeed, fixture.SecondSeed, CircularRoundDefinitionTests.ReadLaw(mode)),
            _ => fixture,
        };
    }

    private static BSplineSurface CreateForm(double vStart = 0) => new(1, 1,
        [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [vStart, vStart, 1, 1]);

    private static ISurface3d ReadJson(string json) =>
        SurfaceConverter.ToKernel(JsonSerializer.Deserialize<SurfaceRecord>(json)!);
}
