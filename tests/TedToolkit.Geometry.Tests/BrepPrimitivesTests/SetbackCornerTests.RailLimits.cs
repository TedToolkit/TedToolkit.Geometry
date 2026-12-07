using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("past-rails", CurvedSetbackLimitKind.PastRails, false)]
    [Arguments("past-rails", CurvedSetbackLimitKind.PastRails, true)]
    [Arguments("past-guide", CurvedSetbackLimitKind.PastGuide, false)]
    public async Task Should_report_the_native_curved_setback_distance_limit(string name, CurvedSetbackLimitKind kind, bool scaled)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord("setback_rail_limits",
            "TEDTOOLKIT_SETBACK_RAIL_LIMITS_REFERENCE", "shallow-raw");
        var raw = ReadLimitSource(source, observations["source-edge-tolerances"]);
        var (vertex, rounds) = ReadRawCurvedSelection(raw, new(8, 6, 20), "shallow-d-prism");
        var narrow = rounds[0].Edge;
        var scale = scaled ? 2 : 1;
        if (scaled)
        {
            raw = raw.Transform(Transform3d.Identity.Scale(new(2, 2, 2)).Rotate(new(2, 1, -1), .29).Translate(new(7, -9, 12)));
            for (var i = 0; i < rounds.Length; i++)
                rounds[i] = rounds[i] with { Radius = scale * rounds[i].Radius };
            Array.Reverse(rounds);
        }
        var record = BrepConverter.ToRecordWithRadialUses(raw);
        raw = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!, validateTopology: true);

        var expected = observations[name];
        var tolerance = scale * 4e-5;
        await Assert.That(raw.GetEdge(narrow).Tolerance).IsEqualTo(scale * expected[2]).Within(1e-13);
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(raw, vertex, rounds, scale * expected[0],
            out var refused, out var limit, tolerance)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(limit).IsNotNull();
        await Assert.That(limit!.Value.Kind).IsEqualTo(kind);
        await Assert.That(limit.Value.Edge).IsEqualTo(narrow);
        await Assert.That(limit.Value.Distance).IsEqualTo(scale * expected[1]).Within(1e-9);

        var fits = ExactRoundBuilder.TryInsertCurvedSetback(raw, vertex, rounds, limit.Value.Distance,
            out var retry, out var retryLimit, tolerance);
        if (kind == CurvedSetbackLimitKind.PastRails)
        {
            await Assert.That(fits).IsTrue();
            await Assert.That(retry!.IsManifoldSolid).IsTrue();
            await Assert.That(retryLimit).IsNull();
        }
        else
        {
            await Assert.That(fits).IsFalse();
            await Assert.That(retry).IsNull();
            await Assert.That(retryLimit!.Value.Kind).IsEqualTo(CurvedSetbackLimitKind.PastRails);
            await Assert.That(retryLimit.Value.Distance).IsEqualTo(observations["past-rails"][1]).Within(1e-9);
        }
    }

    private static Brep ReadLimitSource(JsonElement source, double[] tolerances)
    {
        var record = SolidCoreBrepReference.Read(source);
        if (tolerances.Length != record.Edges.Length)
            throw new InvalidDataException("The reference needs one source tolerance per edge.");
        record = record with { Edges = record.Edges.Select((edge, i) => edge with { Tolerance = tolerances[i] }).ToImmutableArray() };
        return BrepConverter.ToKernel(record, validateTopology: true);
    }
}
