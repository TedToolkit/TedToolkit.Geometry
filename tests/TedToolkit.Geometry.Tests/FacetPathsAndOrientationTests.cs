using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetPathsAndOrientationTests
{
    [Test]
    [Arguments("signed-planar-line")]
    [Arguments("large-planar-direction")]
    [Arguments("zero-planar-direction")]
    public async Task Should_match_the_pinned_planar_line_parameter_units(string key)
    {
        var native = await Read(key);
        var expected = native.GetProperty("samples");
        var direction = Planar(native.GetProperty("direction"));
        var ok = FacetParametricLine2d.TryCreate(Planar(native.GetProperty("origin")), new(direction.X, direction.Y),
            Number(native.GetProperty("distance")), out var line);
        await Assert.That(ok).IsEqualTo(expected.ValueKind != JsonValueKind.Null);
        if (ok)
        {
            var parameters = native.GetProperty("parameters");
            for (var i = 0; i < parameters.GetArrayLength(); i++)
                await Near(line.Evaluate(parameters[i].GetDouble()), Planar(expected[i]));
        }
    }

    [Test]
    [Arguments("signed-spatial-line")]
    [Arguments("stationary-spatial-line")]
    [Arguments("tiny-spatial-direction")]
    public async Task Should_match_the_pinned_spatial_line_parameter_units(string key)
    {
        var native = await Read(key);
        var expected = native.GetProperty("samples");
        var direction = Spatial(native.GetProperty("direction")).OffsetFrom(default);
        var ok = FacetParametricLine3d.TryCreate(Spatial(native.GetProperty("origin")), direction,
            Number(native.GetProperty("distance")), out var line);
        await Assert.That(ok).IsEqualTo(expected.ValueKind != JsonValueKind.Null);
        if (ok)
        {
            var parameters = native.GetProperty("parameters");
            for (var i = 0; i < parameters.GetArrayLength(); i++)
            {
                var point = line.Evaluate(parameters[i].GetDouble());
                var target = Spatial(expected[i]);
                await Near(new(point.X, point.Y), new(target.X, target.Y));
                await Assert.That(point.Z).IsEqualTo(target.Z).Within(1e-11);
            }
        }
    }

    [Test]
    [Arguments("near-planar-seam")]
    [Arguments("at-planar-seam-tolerance")]
    public async Task Should_match_planar_sample_chain_join(string key)
    {
        var native = await Read(key);
        var chain = native.GetProperty("chain").EnumerateArray().Select(Planar).ToArray();
        var piece = native.GetProperty("piece").EnumerateArray().Select(Planar).ToArray();
        await Assert.That(FacetSampledPaths.Append(chain, piece)
            .SequenceEqual(native.GetProperty("joined").EnumerateArray().Select(Planar))).IsTrue();
    }

    [Test]
    [Arguments("near-spatial-seam")]
    [Arguments("empty-spatial-chain")]
    public async Task Should_match_spatial_sample_chain_join(string key)
    {
        var native = await Read(key);
        var chain = native.GetProperty("chain").EnumerateArray().Select(Spatial).ToArray();
        var piece = native.GetProperty("piece").EnumerateArray().Select(Spatial).ToArray();
        await Assert.That(FacetSampledPaths.Append(chain, piece)
            .SequenceEqual(native.GetProperty("joined").EnumerateArray().Select(Spatial))).IsTrue();
    }

    [Test]
    [Arguments("repeated-end-of-ring")]
    [Arguments("short-ring")]
    [Arguments("at-ring-end-tolerance")]
    public async Task Should_match_source_ring_closing_corner_removal(string key)
    {
        var native = await Read(key);
        var points = native.GetProperty("input").EnumerateArray().Select(Planar).ToArray();
        var expected = native.GetProperty("opened");
        var ok = FacetSampledPaths.TryOpenRing(points, out var ring);
        await Assert.That(ok).IsEqualTo(expected.ValueKind != JsonValueKind.Null);
        if (ok)
            await Assert.That(ring.SequenceEqual(expected.EnumerateArray().Select(Planar))).IsTrue();
    }

    [Test]
    public async Task Should_match_source_bounds_union_and_heading()
    {
        var native = await Read("union-and-heading");
        var union = FacetExchangeOperations.UnionBounds(Bounds(native.GetProperty("first")), Bounds(native.GetProperty("second")));
        await Assert.That(union).IsEqualTo(Bounds(native.GetProperty("union")));
        var direction = Planar(native.GetProperty("direction"));
        await Assert.That(FacetExchangeOperations.GetHeading(new(direction.X, direction.Y)))
            .IsEqualTo(native.GetProperty("heading").GetDouble()).Within(1e-12);
    }

    [Test]
    [Arguments("closed-outward")]
    [Arguments("closed-inward")]
    [Arguments("mixed-closed-winding")]
    [Arguments("open-sheet-winding")]
    [Arguments("nonmanifold-three-uses")]
    [Arguments("bad-winding-index")]
    [Arguments("nonfinite-unused-winding-point")]
    [Arguments("translated-inward")]
    public async Task Should_match_the_pinned_local_sheet_and_closed_component_winding(string key)
    {
        var native = await Read(key);
        var mesh = Mesh(native);
        var success = FacetExchangeOperations.TryOrient(mesh, out var oriented);
        await MatchResult(native, mesh, success, oriented);
    }

    [Test]
    [Arguments("doubled-area-strict")]
    [Arguments("sliver-negative-threshold")]
    [Arguments("sliver-nan-threshold")]
    [Arguments("sliver-missing-index")]
    public async Task Should_match_native_sliver_threshold_and_refusals(string key)
    {
        var native = await Read(key);
        var mesh = Mesh(native);
        var success = FacetExchangeOperations.TryRemoveSlivers(mesh, Number(native.GetProperty("minimum")), out var cleaned);
        await MatchResult(native, mesh, success, cleaned);
    }

    private static async Task MatchResult(JsonElement native, FacetMeshRecord source, bool success, FacetMeshRecord? result)
    {
        await Assert.That(success).IsEqualTo(native.GetProperty("accepted").GetBoolean());
        if (result is null)
            return;
        await Assert.That(result.Positions.SequenceEqual(source.Positions)).IsTrue();
        await Assert.That(result.Triangles.SequenceEqual(native.GetProperty("result").EnumerateArray().Select(Triangle))).IsTrue();
    }

    private static FacetMeshRecord Mesh(JsonElement m) =>
        new([.. m.GetProperty("points").EnumerateArray().Select(Coordinate)], [.. m.GetProperty("triangles").EnumerateArray().Select(Triangle)]);

    private static FacetMeshBoundsRecord Bounds(JsonElement b) => new(Coordinate(b[0]), Coordinate(b[1]));
    private static FacetTriangleRecord Triangle(JsonElement t) => new(t[0].GetUInt32(), t[1].GetUInt32(), t[2].GetUInt32());
    private static Coordinate3 Coordinate(JsonElement p) => new(Number(p[0]), Number(p[1]), Number(p[2]));
    private static Point3d Spatial(JsonElement p) => new(Number(p[0]), Number(p[1]), Number(p[2]));
    private static Point2d Planar(JsonElement p) => new(Number(p[0]), Number(p[1]));
    private static double Number(JsonElement n) => n.ValueKind == JsonValueKind.String ? double.NaN : n.GetDouble();

    private static async Task Near(Point2d actual, Point2d expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-11);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-11);
    }

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_paths_and_orientation", "TEDTOOLKIT_FACET_PATHS_AND_ORIENTATION_REFERENCE", key)).Record;
}
