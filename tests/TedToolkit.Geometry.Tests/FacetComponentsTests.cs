using System.Text.Json;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetComponentsTests
{
    [Test]
    [Arguments("empty")]
    [Arguments("tetrahedron")]
    [Arguments("interleaved-vertex-contact")]
    [Arguments("same-edge-direction")]
    [Arguments("collapsed-edge")]
    [Arguments("collapsed-triangle")]
    [Arguments("opposite-edge")]
    [Arguments("opposite-coincident-triangles")]
    [Arguments("three-uses")]
    [Arguments("mixed-fan-and-open")]
    [Arguments("maximum-vertex-identifiers")]
    [Arguments("source-order")]
    public async Task Should_match_native_component_order_members_and_closure(string key)
    {
        var native = (await SolidCoreReference.ReadRecord(
            "facet_components", "TEDTOOLKIT_FACET_COMPONENTS_REFERENCE", key)).Record;
        var input = native.GetProperty("triangles").EnumerateArray().Select(ReadTriangle).ToArray();
        var expected = native.GetProperty("components");
        var result = FacetComponents.GetComponents(input);
        await Assert.That(result.Length).IsEqualTo(expected.GetArrayLength()).Because(key);
        for (var i = 0; i < result.Length; i++)
        {
            var restored = JsonSerializer.Deserialize<FacetComponentRecord>(JsonSerializer.Serialize(result[i]))!;
            await Assert.That(restored.Closure.ToString()).IsEqualTo(expected[i].GetProperty("closure").GetString());
            var expectedTriangles = expected[i].GetProperty("triangles").EnumerateArray().Select(ReadTriangle);
            await Assert.That(restored.Triangles.SequenceEqual(expectedTriangles)).IsTrue().Because(key);
        }
    }

    private static FacetTriangleRecord ReadTriangle(JsonElement triangle) =>
        new(triangle[0].GetUInt32(), triangle[1].GetUInt32(), triangle[2].GetUInt32());
}
