using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetShellsTests
{
    [Test]
    [Arguments("empty-shell")]
    [Arguments("separate-closed-islands")]
    [Arguments("vertex-contact-island")]
    [Arguments("exact-exploded-corners")]
    [Arguments("quantized-but-not-exact")]
    [Arguments("duplicate-balanced-shell")]
    [Arguments("open-shell-retained")]
    [Arguments("bad-shell-index")]
    public async Task Should_match_exact_closure_and_source_island_indices(string key)
    {
        var native = await Read(key);
        var input = Mesh(native.GetProperty("input"));
        await Assert.That(FacetExchangeOperations.IsExactlyClosed(input)).IsEqualTo(native.GetProperty("shown").GetBoolean());
        await Assert.That(FacetExchangeOperations.Measure(input).IsClosed).IsEqualTo(native.GetProperty("quantized").GetBoolean());
        var islands = FacetExchangeOperations.GetClosedIslands(input);
        var expected = native.GetProperty("islands");
        await Assert.That(islands.Length).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < islands.Length; i++)
            await Match(islands[i], Mesh(expected[i]));
    }

    [Test]
    [Arguments("smallest-enclosing-shell")]
    [Arguments("inward-outside-is-unowned")]
    [Arguments("same-size-is-unowned")]
    [Arguments("only-outward-shells")]
    [Arguments("invalid-owner-triangle")]
    public async Task Should_match_pinned_cavity_ownership_and_owner_validation(string key)
    {
        var native = await Read(key);
        var shells = native.GetProperty("shells").EnumerateArray().Select(Mesh).ToArray();
        var expected = native.GetProperty("owners");
        var success = FacetExchangeOperations.TryAssignCavityOwners(shells, out var actual);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null);
        if (success)
        {
            var owners = expected.EnumerateArray()
                .Select(owner => owner.ValueKind == JsonValueKind.Null ? (int?)null : owner.GetInt32());
            await Assert.That(actual.SequenceEqual(owners)).IsTrue();
        }
    }

    [Test]
    [Arguments("orient-keep-cavity")]
    [Arguments("orient-flip-detached-inward")]
    [Arguments("orient-open-sheet")]
    [Arguments("orient-bad-index")]
    [Arguments("orient-nonfinite")]
    public async Task Should_match_material_orientation_and_preserve_inward_cavities(string key)
    {
        var native = await Read(key);
        var expected = native.GetProperty("output");
        var success = FacetExchangeOperations.TryOrientMaterialBoundary(Mesh(native.GetProperty("input")), out var oriented);
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null);
        if (oriented is not null)
        {
            await Match(oriented, Mesh(expected));
            await Assert.That(FacetExchangeOperations.Measure(oriented).SignedVolume)
                .IsEqualTo(native.GetProperty("volume").GetDouble()).Within(1e-9);
        }
    }

    private static async Task Match(FacetMeshRecord actual, FacetMeshRecord expected)
    {
        await Assert.That(actual.Positions.SequenceEqual(expected.Positions)).IsTrue();
        await Assert.That(actual.Triangles.SequenceEqual(expected.Triangles)).IsTrue();
    }

    private static FacetMeshRecord Mesh(JsonElement m) => new(
        [.. m.GetProperty("points").EnumerateArray().Select(p => new Coordinate3(Number(p[0]), Number(p[1]), Number(p[2])))],
        [.. m.GetProperty("triangles").EnumerateArray().Select(t => new FacetTriangleRecord(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32()))]);

    private static double Number(JsonElement n) => n.ValueKind == JsonValueKind.String ? double.NaN : n.GetDouble();

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_shells", "TEDTOOLKIT_FACET_SHELLS_REFERENCE", key)).Record;
}
