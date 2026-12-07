using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetSourceMeshTests
{
    [Test]
    [Arguments("nontransitive")]
    [Arguments("bad-index")]
    [Arguments("zero-tolerance")]
    [Arguments("nan-tolerance")]
    [Arguments("overflowed-cell-width")]
    [Arguments("nonfinite-point")]
    [Arguments("empty-weld")]
    [Arguments("cell-search-order")]
    [Arguments("saturated-cells")]
    public async Task Should_match_native_weld_order_collapse_and_refusals(string key)
    {
        var reference = await Read(key);
        var input = ReadMesh(reference.GetProperty("input"));
        var expected = reference.GetProperty("welded");
        var success = FacetExchangeOperations.TryWeld(input, Number(reference.GetProperty("tolerance")), out var actual);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (actual is not null)
        {
            var restored = JsonSerializer.Deserialize<FacetMeshRecord>(JsonSerializer.Serialize(actual))!;
            await MatchMesh(restored, ReadMesh(expected));
        }
    }

    [Test]
    [Arguments("tetrahedron")]
    [Arguments("reversed")]
    [Arguments("translated")]
    [Arguments("unreferenced-nonfinite-corner")]
    [Arguments("balanced-duplicate-faces")]
    [Arguments("missing-index")]
    [Arguments("open-volume")]
    [Arguments("empty-mesh")]
    [Arguments("point-mean")]
    [Arguments("quantized-closure")]
    [Arguments("quantized-open")]
    public async Task Should_match_native_mesh_measurements_and_outward_winding(string key)
    {
        var expected = await Read(key);
        var input = ReadMesh(expected.GetProperty("input"));
        var actual = FacetExchangeOperations.Measure(input);
        await Assert.That(actual.SignedVolume).IsEqualTo(expected.GetProperty("volume").GetDouble()).Within(1e-10);
        await Assert.That(actual.Area).IsEqualTo(expected.GetProperty("area").GetDouble()).Within(1e-10);
        await Assert.That(actual.IsClosed).IsEqualTo(expected.GetProperty("closed").GetBoolean());
        var center = Point(expected.GetProperty("center"));
        await WithinRounding(actual.Center.X, center.X);
        await WithinRounding(actual.Center.Y, center.Y);
        await WithinRounding(actual.Center.Z, center.Z);
        var bounds = expected.GetProperty("bounds");
        if (bounds.ValueKind == JsonValueKind.Null)
            await Assert.That(actual.Bounds).IsNull();
        else
            await Assert.That(actual.Bounds).IsEqualTo(new FacetMeshBoundsRecord(Point(bounds[0]), Point(bounds[1])));
        var oriented = FacetExchangeOperations.WithOutwardOrientation(input);
        await Assert.That(oriented.Triangles.SequenceEqual(expected.GetProperty("outward").EnumerateArray().Select(Triangle))).IsTrue();
    }

    [Test]
    public async Task Should_preserve_shifted_indices_and_order_when_appending_mapping_and_reversing()
    {
        var expected = await Read("append-map-reverse");
        var first = ReadMesh(expected.GetProperty("first"));
        var second = ReadMesh(expected.GetProperty("second"));
        var combined = first.Append(second).MapPositions(p => new(p.X + 7, p.Y - 11, p.Z * 2)).WithReversedOrientation();
        await MatchMesh(combined, ReadMesh(expected.GetProperty("combined")));
    }

    private static async Task WithinRounding(double actual, double expected) =>
        await Assert.That(actual).IsEqualTo(expected).Within(Math.Max(1e-10, Math.Abs(Math.BitIncrement(expected) - expected) * 2));

    private static async Task MatchMesh(FacetMeshRecord actual, FacetMeshRecord expected)
    {
        await Assert.That(actual.Positions.SequenceEqual(expected.Positions)).IsTrue();
        await Assert.That(actual.Triangles.SequenceEqual(expected.Triangles)).IsTrue();
    }

    private static FacetMeshRecord ReadMesh(JsonElement mesh) =>
        new([.. mesh.GetProperty("points").EnumerateArray().Select(Point)],
            [.. mesh.GetProperty("triangles").EnumerateArray().Select(Triangle)]);

    private static FacetTriangleRecord Triangle(JsonElement t) => new(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32());
    private static Coordinate3 Point(JsonElement p) => new(Number(p[0]), Number(p[1]), Number(p[2]));
    private static double Number(JsonElement element) => element.ValueKind == JsonValueKind.String ? double.NaN : element.GetDouble();

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_source_mesh", "TEDTOOLKIT_FACET_SOURCE_MESH_REFERENCE", key)).Record;
}
