using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetMappedSectionsTests
{
    [Test]
    [Arguments("nested-rigid")]
    [Arguments("nested-reflection")]
    [Arguments("reflected-oblique-direction")]
    [Arguments("rotated-profile-under-nonuniform-map")]
    [Arguments("folded-rotated-map")]
    [Arguments("sheared-mid-frame")]
    [Arguments("collapsed-axis")]
    public async Task Should_match_nested_rigid_scaled_and_mirrored_rust_frames(string key)
    {
        var native = await Read(key);
        var matrix = native.GetProperty("map");
        FacetAxisMapRecord? axes = matrix.ValueKind == JsonValueKind.Null ? null :
            new(Point(matrix[1]), Point(matrix[0][0]), Point(matrix[0][1]), Point(matrix[0][2]));
        var frame = new FacetMappedFrameRecord(Placement(native.GetProperty("outer")), axes, Placement(native.GetProperty("inner")));
        var image = FacetExchangeOperations.TransformPoint(frame, Point(native.GetProperty("probe")));
        await MatchPoint(image, Point(native.GetProperty("point")));
        var expectedFolded = native.GetProperty("folded");
        var folded = FacetExchangeOperations.TryFoldPlacement(frame, out var foldedPlacement);
        await Assert.That(folded).IsEqualTo(expectedFolded.ValueKind != JsonValueKind.Null).Because(key);
        if (folded)
            await MatchPlacement(foldedPlacement, Placement(expectedFolded));

        var expected = native.GetProperty("sweep");
        var good = FacetExchangeOperations.TryMapSweep(frame, Placement(native.GetProperty("position")),
            Point(native.GetProperty("direction")), native.GetProperty("depth").GetDouble(), out var sweep);
        await Assert.That(good).IsEqualTo(expected.ValueKind != JsonValueKind.Null).Because(key);
        if (sweep is not null)
        {
            await MatchPlacement(sweep.Placement, Placement(expected.GetProperty("placement")));
            await MatchPoint(sweep.Direction, Point(expected.GetProperty("direction")));
            await Assert.That(sweep.Depth).IsEqualTo(expected.GetProperty("depth").GetDouble()).Within(1e-10);
            var ring = native.GetProperty("ring").EnumerateArray()
                .Select(p => new Coordinate2(p[0].GetDouble(), p[1].GetDouble())).ToArray();
            await MatchRing(sweep.TransformRing(ring).Select(p => new Point2d(p.X, p.Y)).ToArray(), expected.GetProperty("ring"));
        }
    }

    [Test]
    [Arguments("basis-from-normal-and-reference")]
    [Arguments("basis-fallback-parallel-reference")]
    [Arguments("basis-degenerate-and-missing")]
    public async Task Should_match_normalization_and_fallback_of_source_axes(string key)
    {
        var native = await Read(key);
        var origin = Point(native.GetProperty("origin"));
        var normal = OptionalPoint(native.GetProperty("normal"));
        var reference = OptionalPoint(native.GetProperty("reference"));
        var actual = FacetExchangeOperations.CreateRigidPlacement(origin, normal, reference);
        await MatchPlacement(actual, Placement(native.GetProperty("placement")));
        var map = FacetExchangeOperations.CreateAxisMap(origin, Point(native.GetProperty("scales")), reference, zAxis: normal);
        var axes = native.GetProperty("axes");
        await MatchPoint(map.Origin, origin);
        await MatchPoint(map.XAxis, Point(axes[0]));
        await MatchPoint(map.YAxis, Point(axes[1]));
        await MatchPoint(map.ZAxis, Point(axes[2]));
    }

    [Test]
    public async Task Should_match_centered_steel_section_and_bore_outline_coordinates()
    {
        var native = await Read("section-families");
        var circle = FacetSectionOutlines.Circle(7, 11);
        await MatchRing(FacetSectionOutlines.Rectangle(6, 10, 1), native.GetProperty("rectangle"));
        await MatchRing(circle, native.GetProperty("circle"));
        await MatchRing(FacetSectionOutlines.InnerCircle(circle.AsSpan(), 7, 2), native.GetProperty("bore"));
        await MatchRing(FacetSectionOutlines.ISection(8, 10, 2, 1), native.GetProperty("i"));
        await MatchRing(FacetSectionOutlines.LippedChannel(12, 8, 1, 3), native.GetProperty("c"));
        await MatchRing(FacetSectionOutlines.LippedChannel(12, 8, 1, .5), native.GetProperty("cShort"));
        await MatchRing(FacetSectionOutlines.Channel(12, 8, 2, 1.5), native.GetProperty("u"));
    }

    private static async Task MatchRing(IReadOnlyList<Point2d> actual, JsonElement expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < actual.Count; i++)
        {
            await Assert.That(actual[i].X).IsEqualTo(expected[i][0].GetDouble()).Within(1e-10);
            await Assert.That(actual[i].Y).IsEqualTo(expected[i][1].GetDouble()).Within(1e-10);
        }
    }

    private static async Task MatchPlacement(FacetPlacementRecord actual, FacetPlacementRecord expected)
    {
        await MatchPoint(actual.Origin, expected.Origin);
        await MatchPoint(actual.XAxis, expected.XAxis);
        await MatchPoint(actual.ZAxis, expected.ZAxis);
    }

    private static async Task MatchPoint(Coordinate3 actual, Coordinate3 expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-10);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-10);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-10);
    }

    private static FacetPlacementRecord Placement(JsonElement p) =>
        new(Point(p.GetProperty("origin")), Point(p.GetProperty("x")), Point(p.GetProperty("z")));

    private static Coordinate3 Point(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());
    private static Coordinate3? OptionalPoint(JsonElement p) => p.ValueKind == JsonValueKind.Null ? null : Point(p);

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_mapped_sections", "TEDTOOLKIT_FACET_MAPPED_SECTIONS_REFERENCE", key)).Record;
}
