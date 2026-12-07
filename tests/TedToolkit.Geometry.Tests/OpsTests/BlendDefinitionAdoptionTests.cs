using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class BlendDefinitionAdoptionTests
{
    private static readonly BrepFaceId Face = new(0);

    /// <summary>Matches native definition lookup, recertification, evaluation, and refusal cases.</summary>
    [Test]
    public async Task Should_adopt_a_definition_on_its_portable_spline_form()
    {
        var observations = await SolidCoreReference.ReadObservations("offset_ruled_and_blend_definitions",
            "TEDTOOLKIT_OFFSET_RULED_AND_BLEND_DEFINITIONS_REFERENCE");
        var native = observations["blend-definition"];
        const double bound = .001;
        var source = Sheet(.00025);
        var sourceRecord = BrepConverter.ToRecord(source.WithProceduralBlend(Face, CreateDefinition(), bound));
        var extracted = BrepOperations.GetProceduralBlendDefinitions(sourceRecord);
        await Assert.That(extracted.Length).IsEqualTo((int)native[0]);
        await Assert.That(extracted[0]).IsNotNull();

        var definition = extracted[0]!;
        var plain = BrepConverter.ToRecord(source);
        await Assert.That(BrepOperations.GetProceduralBlendDefinitions(plain)[0] is null).IsEqualTo(native[1] == 1);
        var adopted = BrepOperations.AdoptProceduralBlendDefinitions(plain, [(Face, definition)]);
        await Assert.That(BrepOperations.GetProceduralBlendDefinitions(adopted)[0] is not null).IsEqualTo(native[2] == 1);
        await Assert.That(adopted.Faces[0].Surface == plain.Faces[0].Surface).IsTrue();
        await Assert.That(adopted.Edges == plain.Edges && adopted.Loops == plain.Loops).IsTrue();

        var restored = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(adopted))!;
        var blend = BrepConverter.ToKernel(restored).GetFace(Face).ProceduralBlend!;
        await Assert.That(blend.FormDeviationBound).IsEqualTo(native[3]);
        var index = 4;
        foreach (var (u, v) in new[] { (0d, 0d), (.27d, .64d), (1d, 1d) })
        {
            var net = blend.NurbsForm.Evaluate(u, v);
            var physical = blend.Evaluate(u, v);
            await Assert.That(net.OffsetFrom(new(native[index], native[index + 1], native[index + 2])).Length).IsLessThan(1e-10);
            await Assert.That(physical.OffsetFrom(new(native[index + 3], native[index + 4], native[index + 5])).Length).IsLessThan(1e-10);
            index += 6;
        }

        var mismatch = BrepConverter.ToRecord(Sheet(.2));
        await Assert.That(native[index]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.AdoptProceduralBlendDefinitions(mismatch, [(Face, definition)]))
            .Throws<ArgumentException>();
        await Assert.That(native[index + 1]).IsEqualTo(1);
        await Assert.That(() => BrepOperations.AdoptProceduralBlendDefinitions(plain, [(Face, definition), (new(1), definition)]))
            .Throws<ArgumentException>();
        await Assert.That(BrepOperations.GetProceduralBlendDefinitions(plain)[0]).IsNull();
    }

    private static Brep Sheet(double shift)
    {
        var controls = Enumerable.Range(0, 4).SelectMany(i => new Point3d[]
        {
            new(shift + i * (10d / 3), 0, 2), new(shift + i * (10d / 3), 2, 0),
        }).ToArray();
        var net = new BSplineSurface(3, 1, controls, [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 1, 1]);
        return BrepPrimitives.CreateRectangularSplineSheet(net, null);
    }

    private static ChamferSurface3d CreateDefinition()
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));
        var second = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var leader = new LineSegment3d(new(0, 2, 2), new(10, 2, 2));
        var seed = new BSplineCurve2d(1, [new(0, 2), new(10, 2)], [0, 0, 1, 1]);
        return ExactRoundBuilder.CreateChamferSurface(first, second, leader, seed, seed,
            new SetbackChamfer(2, 2, Math.PI / 2), reverseFirstNormal: true);
    }
}
