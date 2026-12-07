using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetPolygonTriangulationTests
{
    [Test]
    [Arguments("square")]
    [Arguments("reverse-winding")]
    [Arguments("straight-run")]
    [Arguments("collinear")]
    [Arguments("crossed")]
    [Arguments("self-touch")]
    [Arguments("touching-hole")]
    [Arguments("short-hole")]
    [Arguments("empty")]
    [Arguments("hole-without-outer")]
    [Arguments("nonfinite-corners")]
    [Arguments("translated-t-and-two-holes")]
    public async Task Should_match_native_planar_points_and_triangle_indices(string key)
    {
        var expected = await Read(key);
        var outer = expected.GetProperty("outer").EnumerateArray().Select(Planar).ToArray();
        var holes = expected.GetProperty("holes").EnumerateArray()
            .Select(hole => hole.EnumerateArray().Select(Planar).ToImmutableArray()).ToArray();
        var actual = FacetExchangeOperations.TriangulateFace(outer, holes);
        await Assert.That(actual.Positions.SequenceEqual(expected.GetProperty("points").EnumerateArray().Select(Planar))).IsTrue();
        await Assert.That(actual.Triangles.SequenceEqual(expected.GetProperty("triangles").EnumerateArray().Select(Triangle))).IsTrue();

        if (key == "translated-t-and-two-holes")
        {
            var normalSum = 0d;
            foreach (var triangle in actual.Triangles)
            {
                var a = actual.Positions[(int)triangle.A];
                var b = actual.Positions[(int)triangle.B];
                var c = actual.Positions[(int)triangle.C];
                var area = ((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X)) / 2;
                await Assert.That(area).IsGreaterThanOrEqualTo(0);
                normalSum += area;
            }
            await Assert.That(normalSum).IsEqualTo(36_800).Within(1e-6);
        }
    }

    [Test]
    [Arguments("inclined-face-with-hole")]
    [Arguments("reversed-spatial-face")]
    [Arguments("nearly-planar-spatial-face")]
    [Arguments("undefined-normal-keeps-short-hole")]
    public async Task Should_match_native_spatial_projection_while_retaining_original_points(string key)
    {
        var expected = await Read(key);
        var outer = expected.GetProperty("outer").EnumerateArray().Select(Spatial).ToArray();
        var holes = expected.GetProperty("holes").EnumerateArray()
            .Select(hole => hole.EnumerateArray().Select(Spatial).ToImmutableArray()).ToArray();
        var actual = FacetExchangeOperations.TriangulateFace(outer, holes);
        await Assert.That(actual.Positions.SequenceEqual(expected.GetProperty("points").EnumerateArray().Select(Spatial))).IsTrue();
        await Assert.That(actual.Triangles.SequenceEqual(expected.GetProperty("triangles").EnumerateArray().Select(Triangle))).IsTrue();
    }

    [Test]
    public async Task Should_triangulate_a_recovered_face_without_filling_its_hole()
    {
        var native = (await SolidCoreReference.ReadRecord("facet_face_recovery",
            "TEDTOOLKIT_FACET_FACE_RECOVERY_REFERENCE", "hole")).Record;
        var positions = native.GetProperty("points").EnumerateArray().Select(Spatial).ToArray();
        var triangles = native.GetProperty("triangles").EnumerateArray().Select(Triangle).ToArray();
        await Assert.That(FacetExchangeOperations.TryRecoverFlatFaces(positions, triangles, 0.001, out var faces, out _)).IsTrue();
        var mesh = FacetExchangeOperations.TriangulateFace(faces!, 0);
        await Assert.That(mesh.Triangles.Length).IsEqualTo(8);
        await Assert.That(FacetExchangeOperations.Measure(mesh).Area).IsEqualTo(12).Within(1e-9);
    }

    private static Coordinate2 Planar(JsonElement point) => new(Number(point[0]), Number(point[1]));
    private static Coordinate3 Spatial(JsonElement point) => new(Number(point[0]), Number(point[1]), Number(point[2]));
    private static FacetTriangleRecord Triangle(JsonElement t) => new(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32());

    private static double Number(JsonElement value) => value.ValueKind == JsonValueKind.String
        ? double.Parse(value.GetString()!, System.Globalization.CultureInfo.InvariantCulture)
        : value.GetDouble();

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_polygon_triangulation", "TEDTOOLKIT_FACET_POLYGON_TRIANGULATION_REFERENCE", key)).Record;
}
