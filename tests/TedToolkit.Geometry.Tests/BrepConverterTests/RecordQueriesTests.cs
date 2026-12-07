using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class RecordQueriesTests
{
    private const string Fixture = "record_queries";
    private const string Reference = "TEDTOOLKIT_RECORD_QUERIES_REFERENCE";

    [Test]
    [Arguments("uv-linear")]
    [Arguments("uv-unclamped")]
    [Arguments("uv-rational")]
    [Arguments("uv-constant")]
    [Arguments("uv-empty")]
    public async Task Should_match_native_pcurve_domains_in_authored_parameters(string name)
    {
        var expected = (await SolidCoreReference.ReadObservations(Fixture, Reference))[name];
        UvCurveRecord curve = name switch
        {
            "uv-linear" => new SplineCurve2dRecord(1, [new(0, 0), new(2, 1)], [2, 2, 5, 5]),
            "uv-unclamped" => new SplineCurve2dRecord(2, [new(0, 0), new(1, 1), new(2, 0), new(3, 1)], [-2, -1, 0, 1, 2, 3, 4]),
            "uv-rational" => new HomogeneousSplineCurve2dRecord(2, [new(new(1, 0), 1), new(new(.5, .5), .5), new(new(0, 1), 1)],
                [4, 4, 4, 9, 9, 9]),
            "uv-constant" => new SplineCurve2dRecord(0, [new(1, 2)], [-5, 7]),
            _ => new SplineCurve2dRecord(0, [], []),
        };
        if (name == "uv-empty")
        {
            await Assert.That(expected.SequenceEqual([0d])).IsTrue();
            await Assert.That(() => curve.GetParameterDomain()).Throws<ArgumentException>();
            return;
        }

        var json = JsonSerializer.Serialize<CurveRecord>(curve);
        var restored = (UvCurveRecord)JsonSerializer.Deserialize<CurveRecord>(json)!;
        var active = restored.GetParameterDomain();
        var evaluator = UvCurveConverter.ToKernel(restored);

        await Assert.That(expected[0]).IsEqualTo(1);
        await Assert.That(active).IsEqualTo(new TrimIntervalRecord(expected[1], expected[2]));
        await Assert.That(evaluator.DomainStart).IsEqualTo(active.Start);
        await Assert.That(evaluator.DomainEnd).IsEqualTo(active.End);
    }

    [Test]
    [Arguments("face", MaterialContactKind.Face)]
    [Arguments("edge", MaterialContactKind.Edge)]
    [Arguments("copied-edge", MaterialContactKind.Edge)]
    [Arguments("different-support", MaterialContactKind.Vertex)]
    [Arguments("point", MaterialContactKind.Vertex)]
    [Arguments("near", null)]
    [Arguments("disjoint", null)]
    [Arguments("void", null)]
    public async Task Should_match_the_largest_native_material_contact(string name, MaterialContactKind? kind)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord(Fixture, Reference, $"{name}-body");
        var body = SolidCoreBrepReference.ReadMaterialBody(source);
        var row = observations[name];
        var count = (int)row[0];
        var regions = row.AsSpan(1, count).ToArray().Select(index => (int)index).ToArray();
        var native = row.Skip(count + 1).Chunk(3)
            .Select(item => new MaterialRegionContact((int)item[0], (int)item[1], (MaterialContactKind)item[2])).ToArray();

        var actual = body.GetMaterialRegionContacts();

        await Assert.That(body.GetMaterialRegionIndices().SequenceEqual(regions)).IsTrue();
        await Assert.That(actual.SequenceEqual(native)).IsTrue();
        await Assert.That(actual.Length).IsEqualTo(kind.HasValue ? 1 : 0);
        if (kind is { } contact)
            await Assert.That(actual[0]).IsEqualTo(new MaterialRegionContact(regions[0], regions[1], contact));
        if (name == "void")
        {
            await Assert.That(body.Regions.Count(region => region.IsVoid)).IsEqualTo(1);
            await Assert.That(regions.SequenceEqual([1, 3])).IsTrue();
        }
    }
}
