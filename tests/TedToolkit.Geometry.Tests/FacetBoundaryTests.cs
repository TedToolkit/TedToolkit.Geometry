using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetBoundaryTests
{
    [Test]
    [Arguments("empty-points")]
    [Arguments("transitive")]
    [Arguments("inclusive")]
    [Arguments("adjacent-cells-diagonal")]
    [Arguments("saturated-cells")]
    public async Task Should_match_native_first_occurrence_welds(string key)
    {
        var expected = await Read(key);
        var points = ReadPoints(expected);
        var result = FacetBoundary.GetCoincidentVertices(points, expected.GetProperty("tolerance").GetDouble());
        var representatives = expected.GetProperty("representatives").EnumerateArray().Select(id => id.GetInt32());
        await Assert.That(result.SequenceEqual(representatives)).IsTrue().Because(key);
        await Assert.That(points.SequenceEqual(ReadPoints(expected))).IsTrue();
    }

    [Test]
    [Arguments("touching-rings")]
    [Arguments("separate-rings")]
    [Arguments("unresolved-index")]
    [Arguments("empty-rings")]
    [Arguments("collapsed")]
    [Arguments("closing-duplicate")]
    [Arguments("nonincident-duplicate")]
    [Arguments("zero-precision")]
    [Arguments("nan-precision")]
    [Arguments("nonfinite-corner")]
    [Arguments("exact-precision")]
    [Arguments("near-long-edge")]
    public async Task Should_match_native_resolvability_of_facet_rings(string key)
    {
        var expected = await Read(key);
        var rings = expected.GetProperty("rings").EnumerateArray()
            .Select(ring => ring.EnumerateArray().Select(id => id.GetUInt32()).ToArray()).ToArray();
        var resolvable = FacetBoundary.AreRingsResolvable(ReadPoints(expected), rings, Number(expected.GetProperty("precision")));
        await Assert.That(resolvable).IsEqualTo(expected.GetProperty("resolvable").GetBoolean()).Because(key);
    }

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_boundary", "TEDTOOLKIT_FACET_BOUNDARY_REFERENCE", key)).Record;

    private static Point3d[] ReadPoints(JsonElement observation) => observation.GetProperty("points").EnumerateArray()
        .Select(point => new Point3d(Number(point[0]), Number(point[1]), Number(point[2]))).ToArray();

    private static double Number(JsonElement number) => number.ValueKind == JsonValueKind.String ? double.NaN : number.GetDouble();
}
