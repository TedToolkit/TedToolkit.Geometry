namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("rails-cross", CurvedSetbackLimitKind.RailsCross)]
    [Arguments("concave-fill", CurvedSetbackLimitKind.ConcaveFill)]
    public async Task Should_report_the_native_curved_setback_short_limit(string name, CurvedSetbackLimitKind kind)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord("setback_short_limits",
            "TEDTOOLKIT_SETBACK_SHORT_LIMITS_REFERENCE", "prism-raw");
        var body = ReadLimitSource(source, observations["source-edge-tolerances"]);
        var (vertex, rounds) = ReadRawCurvedSelection(body, new(4, Math.Sqrt(84), 10), "d-prism");
        var expected = observations[name];
        var tolerance = expected[2];

        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, rounds, expected[0],
            out var refused, out var limit, tolerance)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(limit).IsNotNull();
        var reported = limit!.Value;
        await Assert.That(reported.Kind).IsEqualTo(kind);
        await Assert.That(reported.Distance).IsEqualTo(expected[1]).Within(1e-9);
        await Assert.That(reported.Face).IsNull();
        if (kind == CurvedSetbackLimitKind.RailsCross)
        {
            await Assert.That(reported.Edge).IsEqualTo(rounds[1].Edge);
        }
        else
        {
            await Assert.That(reported.Edge).IsNull();
            await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, rounds, reported.Distance,
                out var recovered, tolerance)).IsTrue();
            await Assert.That(recovered!.IsManifoldSolid).IsTrue();
        }
    }
}
