using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetHalfSpaceTests
{
    [Test]
    [Arguments("inward-slab")]
    [Arguments("reversed-slab")]
    [Arguments("opposite-side")]
    [Arguments("slab-outside")]
    [Arguments("touching-bounds")]
    [Arguments("tilted-slab")]
    [Arguments("scaled-lateral-normal")]
    [Arguments("slab-invalid-normal")]
    [Arguments("unordered-bound-corners")]
    public async Task Should_match_the_native_finite_slab_and_its_refusals(string key)
    {
        var native = await Read(key);
        var (halfSpace, bounds, padding) = Input(native);
        var success = FacetExchangeOperations.TryCreateHalfSpaceSlab(halfSpace, bounds, padding, out var prism,
            native.GetProperty("reverseSide").GetBoolean());
        var expected = native.GetProperty("prism");
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (prism is not null)
            await MatchPrism(prism, expected);
    }

    [Test]
    [Arguments("cut-upper-end")]
    [Arguments("cut-lower-end")]
    [Arguments("tilted-needs-clip")]
    [Arguments("reversed-prism-axis")]
    [Arguments("bounded-outside")]
    public async Task Should_match_source_bounded_prism_depth_and_plane_clip_need(string key)
    {
        var native = await Read(key);
        var (halfSpace, bounds, padding) = Input(native);
        var boundary = native.GetProperty("boundary").EnumerateArray().Select(RingPoint).ToArray();
        var success = FacetExchangeOperations.TryCreateBoundedHalfSpacePrism(halfSpace, Placement(native.GetProperty("placement")),
            boundary, bounds, padding, out var prism, out var needsPlaneClip);
        var expected = native.GetProperty("prism");
        await Assert.That(success).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        await Assert.That(needsPlaneClip).IsEqualTo(native.GetProperty("needsClip").GetBoolean());
        if (prism is not null)
            await MatchPrism(prism, expected);
    }

    private static (FacetHalfSpaceRecord Source, FacetMeshBoundsRecord Bounds, double Padding) Input(JsonElement native)
    {
        var source = FacetHalfSpaceRecord.FromPlacement(Placement(native.GetProperty("plane")), native.GetProperty("reversed").GetBoolean());
        var bounds = native.GetProperty("bounds");
        return (source, new FacetMeshBoundsRecord(Point(bounds[0]), Point(bounds[1])), native.GetProperty("padding").GetDouble());
    }

    private static async Task MatchPrism(RecoveredFacetPrismRecord actual, JsonElement expected)
    {
        await Assert.That(actual.Depth).IsEqualTo(expected.GetProperty("depth").GetDouble()).Within(1e-10);
        var placement = Placement(expected.GetProperty("placement"));
        await MatchPoint(actual.Placement.Origin, placement.Origin);
        await MatchPoint(actual.Placement.XAxis, placement.XAxis);
        await MatchPoint(actual.Placement.ZAxis, placement.ZAxis);
        var section = expected.GetProperty("section");
        await Assert.That(actual.Section.Length).IsEqualTo(section.GetArrayLength());
        for (var i = 0; i < actual.Section.Length; i++)
        {
            var point = RingPoint(section[i]);
            await Assert.That(actual.Section[i].X).IsEqualTo(point.X).Within(1e-10);
            await Assert.That(actual.Section[i].Y).IsEqualTo(point.Y).Within(1e-10);
        }
    }

    private static async Task MatchPoint(Coordinate3 actual, Coordinate3 expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-10);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-10);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-10);
    }

    private static FacetPlacementRecord Placement(JsonElement p) =>
        new(Point(p.GetProperty("origin")), Point(p.GetProperty("x")), Point(p.GetProperty("z")));

    private static Coordinate2 RingPoint(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble());
    private static Coordinate3 Point(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_half_space", "TEDTOOLKIT_FACET_HALF_SPACE_REFERENCE", key)).Record;
}
