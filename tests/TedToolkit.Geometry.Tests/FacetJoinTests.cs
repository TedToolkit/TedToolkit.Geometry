using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetJoinTests
{
    [Test]
    [Arguments("nothing-to-join")]
    [Arguments("single-block")]
    [Arguments("coincident-blocks-once")]
    [Arguments("whole-face-contact")]
    [Arguments("partial-face-contact")]
    [Arguments("edge-contact")]
    [Arguments("two-detached-blocks")]
    [Arguments("self-edge-contact")]
    [Arguments("four-blocks-in-contact")]
    [Arguments("near-face-contact")]
    [Arguments("two-sided-pane")]
    [Arguments("inside-out-block")]
    [Arguments("mixed-face-winding")]
    [Arguments("single-missing-face")]
    [Arguments("open-boundary")]
    [Arguments("zero-area-fin")]
    public async Task Should_match_pinned_mesh_join_traversal_and_repair(string key)
    {
        var native = (await SolidCoreReference.ReadRecord("facet_join", "TEDTOOLKIT_FACET_JOIN_REFERENCE", key)).Record;
        var parts = native.GetProperty("parts").EnumerateArray().Select(Mesh).ToArray();
        var joined = FacetExchangeOperations.JoinMeshes(parts);
        var expected = Mesh(native.GetProperty("mesh"));
        await Assert.That(FacetExchangeOperations.IsExactlyClosed(joined)).IsEqualTo(native.GetProperty("closed").GetBoolean()).Because(key);
        await Assert.That(FacetExchangeOperations.GetClosedIslands(joined).Length).IsEqualTo(native.GetProperty("islands").GetInt32());
        var measured = FacetExchangeOperations.Measure(joined);
        await Assert.That(measured.SignedVolume).IsEqualTo(native.GetProperty("volume").GetDouble()).Within(1e-6);
        await Assert.That(measured.Area).IsEqualTo(native.GetProperty("area").GetDouble()).Within(1e-7);
        await Assert.That(joined.Triangles.SequenceEqual(expected.Triangles)).IsTrue().Because(key);
        await Assert.That(joined.Positions.Length).IsEqualTo(expected.Positions.Length);
        for (var i = 0; i < joined.Positions.Length; i++)
        {
            var actualPoint = joined.Positions[i];
            var expectedPoint = expected.Positions[i];
            await Assert.That(actualPoint.X).IsEqualTo(expectedPoint.X).Within(1e-10);
            await Assert.That(actualPoint.Y).IsEqualTo(expectedPoint.Y).Within(1e-10);
            await Assert.That(actualPoint.Z).IsEqualTo(expectedPoint.Z).Within(1e-10);
        }
    }

    private static FacetMeshRecord Mesh(JsonElement m) => new(
        [.. m.GetProperty("points").EnumerateArray().Select(p => new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()))],
        [.. m.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()))]);
}
