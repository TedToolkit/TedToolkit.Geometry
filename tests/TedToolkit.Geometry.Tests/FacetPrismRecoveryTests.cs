using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetPrismRecoveryTests
{
    [Test]
    [Arguments("box")]
    [Arguments("rotated-box")]
    [Arguments("reordered-box")]
    [Arguments("repeated-box-corner")]
    [Arguments("extra-box-corner")]
    [Arguments("missing-box-corner")]
    [Arguments("distorted-box")]
    [Arguments("sheared-box")]
    public async Task Should_match_native_box_recognition_and_pick_a_right_handed_frame(string key)
    {
        var native = await Read(key);
        var points = native.GetProperty("points").EnumerateArray().Select(Point).ToArray();
        var expected = native.GetProperty("prism");
        var success = FacetExchangeOperations.TryRecoverBox(points, out var prism);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (prism is not null)
            await MatchPrism(JsonSerializer.Deserialize<RecoveredFacetPrismRecord>(JsonSerializer.Serialize(prism))!, expected);
    }

    [Test]
    [Arguments("triangle-prism")]
    [Arguments("tilted-prism")]
    [Arguments("volume-within-tolerance")]
    [Arguments("wrong-volume")]
    [Arguments("negative-volume")]
    [Arguments("missing-facet-corner")]
    [Arguments("collapsed-facet")]
    [Arguments("skew-sides")]
    [Arguments("face-count-limit")]
    [Arguments("multi-ring-cap")]
    public async Task Should_match_native_prism_from_mesh_faces_and_volume_witness(string key)
    {
        var native = await Read(key);
        var triangles = native.GetProperty("triangles").EnumerateArray()
            .Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32())).ToArray();
        if (native.TryGetProperty("count", out var count))
            triangles = Enumerable.Range(0, count.GetInt32()).Select(i => triangles[i % triangles.Length]).ToArray();
        var mesh = new FacetMeshRecord([.. native.GetProperty("points").EnumerateArray().Select(Point)], triangles.ToImmutableArray());
        var expected = native.GetProperty("prism");
        var success = FacetExchangeOperations.TryRecoverPrism(mesh, native.GetProperty("volume").GetDouble(), out var prism);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (prism is not null)
            await MatchPrism(prism, expected);

        if (key == "triangle-prism")
        {
            await Assert.That(FacetExchangeOperations.TryRecoverPrism(mesh, out var measured)).IsTrue();
            await MatchPrism(measured!, expected);
            await Assert.That(FacetExchangeOperations.TryRecoverPrism(mesh.WithReversedOrientation(), out _)).IsFalse();
        }
    }

    private static async Task MatchPrism(RecoveredFacetPrismRecord actual, JsonElement expected)
    {
        await Assert.That(actual.Depth).IsEqualTo(expected.GetProperty("depth").GetDouble()).Within(1e-9);
        await MatchPoint(actual.Placement.Origin, Point(expected.GetProperty("origin")));
        await MatchPoint(actual.Placement.XAxis, Point(expected.GetProperty("x")));
        await MatchPoint(actual.Placement.ZAxis, Point(expected.GetProperty("z")));
        var section = expected.GetProperty("section");
        await Assert.That(actual.Section.Length).IsEqualTo(section.GetArrayLength());
        for (var i = 0; i < actual.Section.Length; i++)
        {
            await Assert.That(actual.Section[i].X).IsEqualTo(section[i][0].GetDouble()).Within(1e-9);
            await Assert.That(actual.Section[i].Y).IsEqualTo(section[i][1].GetDouble()).Within(1e-9);
        }
    }

    private static async Task MatchPoint(Coordinate3 actual, Coordinate3 expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-9);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-9);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-9);
    }

    private static Coordinate3 Point(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_prism_recovery", "TEDTOOLKIT_FACET_PRISM_RECOVERY_REFERENCE", key)).Record;
}
