namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class SetbackCornerTests
{
    [Test]
    [Arguments("spring-leaves", CurvedSetbackLimitKind.SpringLeaves, false)]
    [Arguments("spring-leaves", CurvedSetbackLimitKind.SpringLeaves, true)]
    [Arguments("piece-holds-edge", CurvedSetbackLimitKind.PieceHoldsEdge, false)]
    [Arguments("piece-holds-edge", CurvedSetbackLimitKind.PieceHoldsEdge, true)]
    public async Task Should_report_the_native_curved_setback_face_limit(string name, CurvedSetbackLimitKind kind, bool moved)
    {
        var (source, observations) = await SolidCoreReference.ReadRecord("setback_face_limits",
            "TEDTOOLKIT_SETBACK_FACE_LIMITS_REFERENCE", $"{name}-raw");
        var raw = ReadLimitSource(source, observations[$"{name}-edge-tolerances"]);
        var expected = observations[name];
        var (vertex, rounds) = ReadRawCurvedSelection(raw, new(8, 6, 20), "bored-d-prism");
        var body = raw;
        if (moved)
        {
            body = raw.Transform(Transform3d.Identity.Rotate(new(2, -1, 1), .61).Translate(new(-23, 35, 8)));
            Array.Reverse(rounds);
        }

        var tolerance = expected[2];
        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, rounds, expected[0],
            out var refused, out var limit, tolerance)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(limit).IsNotNull();
        var reported = limit!.Value;
        await Assert.That(reported.Kind).IsEqualTo(kind);
        await Assert.That(reported.Distance).IsEqualTo(expected[1]).Within(tolerance);
        await Assert.That(reported.Face).IsNotNull();
        var face = raw.GetFace(reported.Face!.Value);
        await Assert.That(face.Loops.Length).IsEqualTo(2);
        await Assert.That(raw.GetLoop(face.Loops[1]).Edges.ToArray().Any(use => use.Edge == reported.Edge)).IsTrue();
        var bore = raw.GetEdge(reported.Edge!.Value);
        var point = bore.Curve.Evaluate(bore.Interval.Midpoint);
        await Assert.That(double.Hypot(point.X - expected[3], point.Y - expected[4])).IsEqualTo(expected[5]).Within(1e-8);
        await Assert.That(point.Z).IsEqualTo(20).Within(1e-8);

        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, rounds, reported.Distance,
            out var recovered, out var retryLimit, tolerance)).IsTrue();
        await Assert.That(recovered!.IsManifoldSolid).IsTrue();
        await Assert.That(retryLimit).IsNull();

        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, rounds, reported.Distance + tolerance,
            out var taller, out _, tolerance)).IsFalse();
        await Assert.That(taller).IsNull();
    }
}
