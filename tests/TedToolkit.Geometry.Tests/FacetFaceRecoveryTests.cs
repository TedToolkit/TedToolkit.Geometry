using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetFaceRecoveryTests
{
    [Test]
    [Arguments("quad")]
    [Arguments("reverse-quad")]
    [Arguments("same-winding-edge")]
    [Arguments("duplicate-owner")]
    [Arguments("translated-quad")]
    [Arguments("folded-quad")]
    [Arguments("near-planar-quad")]
    [Arguments("near-weld")]
    [Arguments("thin-rim")]
    [Arguments("hole")]
    [Arguments("collapsed-and-invalid")]
    [Arguments("empty")]
    [Arguments("zero-precision")]
    [Arguments("underflow-precision")]
    [Arguments("nonfinite-position")]
    [Arguments("ignored-nonfinite-position")]
    public async Task Should_match_native_compact_polygons_and_refusals(string key)
    {
        var native = await Read(key);
        var (points, triangles, precision) = GetInput(native);
        var expected = native.GetProperty("recovered");
        var accepted = FacetExchangeOperations.TryRecoverFlatFaces(points, triangles, precision, out var actual, out var refusal);
        await Assert.That(accepted).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        await Assert.That(refusal.ToString()).IsEqualTo(native.GetProperty("refusal").GetString());
        if (actual is not null)
        {
            var restored = JsonSerializer.Deserialize<FacetFacesRecord>(JsonSerializer.Serialize(actual))!;
            await CheckFaces(restored, expected);
        }
    }

    [Test]
    [Arguments("tetrahedron-and-fan")]
    [Arguments("open-component")]
    [Arguments("shell-with-no-face")]
    [Arguments("shell-refusal")]
    public async Task Should_match_native_shells_per_facet_component(string key)
    {
        var native = await Read(key);
        var (points, triangles, precision) = GetInput(native);
        var parts = FacetComponents.GetComponents(triangles);
        var expectedParts = native.GetProperty("parts");
        await Assert.That(parts.Length).IsEqualTo(expectedParts.GetArrayLength());
        for (var i = 0; i < parts.Length; i++)
        {
            var expected = expectedParts[i];
            await Assert.That(parts[i].Closure.ToString()).IsEqualTo(expected.GetProperty("closure").GetString());
            var success = FacetExchangeOperations.TryCreateComponentShells(points, parts[i], precision, out var shells, out var refusal);
            var refusalName = expected.GetProperty("refusal").GetString();
            await Assert.That(success).IsEqualTo(refusalName == "None");
            await Assert.That(refusal.ToString()).IsEqualTo(refusalName);
            var expectedShells = expected.GetProperty("shells");
            await Assert.That(shells.Length).IsEqualTo(expectedShells.GetArrayLength());
            for (var j = 0; j < shells.Length; j++)
                await CheckFaces(shells[j], expectedShells[j]);
        }
    }

    private static async Task CheckFaces(FacetFacesRecord actual, JsonElement expected)
    {
        await Assert.That(actual.Points.SequenceEqual(expected.GetProperty("points").EnumerateArray().Select(ReadPoint))).IsTrue();
        await Assert.That(actual.AllTriangles()).IsEqualTo(expected.GetProperty("allTriangles").GetBoolean());
        var polygons = expected.GetProperty("polygons");
        await Assert.That(actual.Polygons.Length).IsEqualTo(polygons.GetArrayLength());
        for (var i = 0; i < actual.Polygons.Length; i++)
        {
            var polygon = actual.Polygons[i];
            var expectedPolygon = polygons[i];
            await Assert.That(polygon.Outer.SequenceEqual(ReadRing(expectedPolygon.GetProperty("outer")))).IsTrue();
            var holes = expectedPolygon.GetProperty("holes");
            await Assert.That(polygon.Holes.Length).IsEqualTo(holes.GetArrayLength());
            for (var j = 0; j < polygon.Holes.Length; j++)
                await Assert.That(polygon.Holes[j].SequenceEqual(ReadRing(holes[j]))).IsTrue();
        }
    }

    private static (Coordinate3[] Points, FacetTriangleRecord[] Triangles, double Precision) GetInput(JsonElement native) =>
        (native.GetProperty("points").EnumerateArray().Select(ReadPoint).ToArray(),
            native.GetProperty("triangles").EnumerateArray().Select(triangle =>
                new FacetTriangleRecord(triangle[0].GetUInt32(), triangle[1].GetUInt32(), triangle[2].GetUInt32())).ToArray(),
            Number(native.GetProperty("precision")));

    private static Coordinate3 ReadPoint(JsonElement p) => new(Number(p[0]), Number(p[1]), Number(p[2]));
    private static IEnumerable<uint> ReadRing(JsonElement ring) => ring.EnumerateArray().Select(id => id.GetUInt32());
    private static double Number(JsonElement number) => number.ValueKind == JsonValueKind.String ? double.NaN : number.GetDouble();

    private static async Task<JsonElement> Read(string key) => (await SolidCoreReference.ReadRecord(
        "facet_face_recovery", "TEDTOOLKIT_FACET_FACE_RECOVERY_REFERENCE", key)).Record;
}
