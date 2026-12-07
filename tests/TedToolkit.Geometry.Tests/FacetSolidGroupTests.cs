using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetSolidGroupTests
{
    [Test]
    [Arguments("face-contact")]
    [Arguments("face-gap-above-tolerance")]
    [Arguments("partial-face-contact")]
    [Arguments("near-edge-without-area")]
    [Arguments("near-corner-without-area")]
    [Arguments("contact-below-area-tolerance")]
    [Arguments("transitive-face-contact")]
    [Arguments("closed-zero-volume-sheet")]
    [Arguments("open-boundary")]
    public async Task Should_match_pinned_face_contact_groups_in_source_order(string key)
    {
        var native = await Read(key);
        var mesh = Mesh(native.GetProperty("input"));
        var expected = native.GetProperty("solids");
        var result = FacetExchangeOperations.GetSolidGroups(mesh);
        await Assert.That(result.Length).IsEqualTo(expected.GetArrayLength()).Because(key);
        for (var i = 0; i < result.Length; i++)
        {
            var wanted = Mesh(expected[i]);
            await Assert.That(result[i].Positions.SequenceEqual(wanted.Positions)).IsTrue();
            await Assert.That(result[i].Triangles.SequenceEqual(wanted.Triangles)).IsTrue();
        }
    }

    [Test]
    public async Task Should_match_the_pinned_bound_on_face_pair_checks()
    {
        var native = await Read("face-pair-budget");
        var offset = native.GetProperty("offset").GetDouble();
        var radius = native.GetProperty("radius").GetDouble();
        var depth = native.GetProperty("depth").GetDouble();
        var sides = native.GetProperty("sides").GetInt32();
        await Assert.That(FacetExchangeOperations.TryCreateTube([new(0, 0, 0), new(0, 0, depth)], radius, sides, out var left)).IsTrue();
        await Assert.That(FacetExchangeOperations.TryCreateTube([new(offset, 0, 0), new(offset, 0, depth)], radius, sides, out var right)).IsTrue();
        var mesh = left!.Append(right!);
        await Assert.That(FacetExchangeOperations.GetClosedIslands(mesh).Length).IsEqualTo(2);
        var result = FacetExchangeOperations.GetSolidGroups(mesh);
        await Assert.That(result.Length).IsEqualTo(native.GetProperty("groups").GetInt32());
        var counts = native.GetProperty("triangles").EnumerateArray().Select(count => count.GetInt32());
        await Assert.That(result.Select(group => group.Triangles.Length).SequenceEqual(counts)).IsTrue();
    }

    private static FacetMeshRecord Mesh(JsonElement m) => new(
        [.. m.GetProperty("points").EnumerateArray().Select(p => new Coordinate3(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble()))],
        [.. m.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()))]);

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_solid_groups", "TEDTOOLKIT_FACET_SOLID_GROUPS_REFERENCE", key)).Record;
}
