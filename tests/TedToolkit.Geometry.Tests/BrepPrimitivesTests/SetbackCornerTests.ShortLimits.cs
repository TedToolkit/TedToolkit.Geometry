using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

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
        var record = SolidCoreBrepReference.Read(source);
        var zones = observations["source-edge-tolerances"];
        record = record with { Edges = [.. record.Edges.Select((edge, i) => edge with { Tolerance = zones[i] })] };
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var (vertex, rounds) = ReadRawCurvedSelection(body, new(4, Math.Sqrt(84), 10), "d-prism");
        var expected = observations[name];
        var tolerance = expected[2];

        if (kind == CurvedSetbackLimitKind.ConcaveFill)
        {
            await CheckPortableConcaveFillRetry(record, vertex, rounds, expected);
            return;
        }

        await Assert.That(ExactRoundBuilder.TryInsertCurvedSetback(body, vertex, rounds, expected[0],
            out var refused, out var limit, tolerance)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(limit).IsNotNull();
        var reported = limit!.Value;
        await Assert.That(reported.Kind).IsEqualTo(kind);
        await Assert.That(reported.Distance).IsEqualTo(expected[1]).Within(1e-9);
        await Assert.That(reported.Face).IsNull();
        await Assert.That(reported.Edge).IsEqualTo(rounds[1].Edge);
    }

    private static async Task CheckPortableConcaveFillRetry(BrepRecord source, BrepVertexId vertex, BrepEdgeRound[] rounds,
        double[] expected)
    {
        var before = JsonSerializer.Serialize(source);
        var accepted = BrepOperations.TryRoundCurvedSetback(source, vertex, rounds, expected[0],
            out var refused, out var refusal, expected[2]);
        await Assert.That(accepted).IsFalse();
        await Assert.That(refused).IsNull();
        var reported = refusal ?? throw new InvalidOperationException("The certified fill must report its retry distance.");
        await Assert.That(reported.Vertex).IsEqualTo(vertex);
        await Assert.That(reported.CornerPoint).IsEqualTo(source.Vertices[vertex.Index].Point);
        await Assert.That(reported.BuildsAtLimit is true).IsTrue();
        await Assert.That(reported.Limit.Kind).IsEqualTo(CurvedSetbackLimitKind.ConcaveFill);
        await Assert.That(reported.Limit.Distance).IsEqualTo(expected[1]).Within(1e-9);
        await Assert.That(reported.Limit.Edge).IsNull();
        await Assert.That(reported.Limit.Face).IsNull();

        var built = BrepOperations.TryRoundCurvedSetback(source, vertex, rounds, reported.Limit.Distance,
            out var retried, out var retryRefusal, expected[2]);
        await Assert.That(built).IsTrue();
        await Assert.That(retryRefusal).IsNull();
        var saved = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(retried)) ??
            throw new InvalidOperationException("The retry must return a portable solid.");
        BrepConverter.ValidateRecord(saved);
        var decoded = BrepConverter.ToKernel(saved, validateTopology: true);
        var full = decoded.CheckBrep(BrepValidationLevel.Full);
        await Assert.That(full.IsValid).IsTrue().Because(string.Join(" | ", full.Findings));
        await Assert.That(decoded.IsManifoldSolid).IsTrue();
        await Assert.That((decoded.Faces.Length, decoded.Edges.Length, decoded.Vertices.Length)).IsEqualTo((13, 30, 19));
        await Assert.That(saved.Faces.Count(face => face.SurfaceLabel is SetbackCornerDefinitionRecord)).IsEqualTo(6);
        await Assert.That(JsonSerializer.Serialize(source)).IsEqualTo(before);
    }
}
