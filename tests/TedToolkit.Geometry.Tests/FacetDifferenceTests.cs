using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetDifferenceTests
{
    [Test]
    [Arguments("corner-cut")]
    [Arguments("internal-cavity")]
    [Arguments("enclosing-tool")]
    [Arguments("identical-boundaries")]
    [Arguments("contact-only")]
    [Arguments("overlap-below-tolerance")]
    [Arguments("empty-tool")]
    [Arguments("work-limit")]
    [Arguments("fragment-budget-limit")]
    [Arguments("invalid-tolerance")]
    [Arguments("invalid-overlapping-facet")]
    [Arguments("irrelevant-invalid-index")]
    [Arguments("invalid-point")]
    [Arguments("translated-cut")]
    [Arguments("skew-tetrahedron-cut")]
    public async Task Should_match_the_pinned_faceted_difference_case_and_fragment_geometry(string key)
    {
        var expected = (await SolidCoreReference.ReadRecord("facet_difference", "TEDTOOLKIT_FACET_DIFFERENCE_REFERENCE", key)).Record;
        var left = Mesh(expected.GetProperty("left"));
        var right = Mesh(expected.GetProperty("right"));
        var success = FacetExchangeOperations.TrySubtract(left, right, expected.GetProperty("tolerance").GetDouble(),
            expected.GetProperty("budget").GetInt64(), out var actual, out var status);
        var kind = expected.GetProperty("kind").GetString();
        await Assert.That(success).IsEqualTo(kind is "Facets" or "Unchanged").Because(key);
        await Assert.That(status.ToString()).IsEqualTo(kind);
        if (status == FacetDifferenceStatusRecord.Unchanged)
        {
            await Assert.That(ReferenceEquals(actual, left)).IsTrue();
            return;
        }
        if (actual is null)
            return;

        var result = Mesh(expected.GetProperty("result"));
        await Assert.That(actual.Triangles.SequenceEqual(result.Triangles)).IsTrue().Because(key);
        await Assert.That(actual.Positions.Length).IsEqualTo(result.Positions.Length);
        for (var i = 0; i < result.Positions.Length; i++)
        {
            var (x, y, z) = actual.Positions[i];
            var (a, b, c) = result.Positions[i];
            await WithinRounding(x, a);
            await WithinRounding(y, b);
            await WithinRounding(z, c);
        }
        var volume = FacetExchangeOperations.Measure(actual).SignedVolume;
        await Assert.That(volume).IsEqualTo(expected.GetProperty("volume").GetDouble()).Within(1e-7);
        if (key is "corner-cut" or "internal-cavity")
            await Assert.That(volume).IsEqualTo(key == "corner-cut" ? 37 : 63).Within(1e-8);
    }

    private static async Task WithinRounding(double actual, double expected) =>
        await Assert.That(actual).IsEqualTo(expected).Within(Math.Max(1e-10, Math.Abs(Math.BitIncrement(expected) - expected) * 2));

    private static FacetMeshRecord Mesh(JsonElement m) => new(
        [.. m.GetProperty("points").EnumerateArray().Select(p => new Coordinate3(Number(p[0]), Number(p[1]), Number(p[2])))],
        [.. m.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()))]);

    private static double Number(JsonElement n) => n.ValueKind == JsonValueKind.String ? double.NaN : n.GetDouble();
}
