using System.Text.Json;

namespace TedToolkit.Geometry.Tests;

internal sealed class FacetCircularSamplingTests
{
    [Test]
    [Arguments("planar-wrap")]
    [Arguments("equal-angles-turn")]
    [Arguments("huge-trim-limited")]
    [Arguments("tiny-span-minimum")]
    [Arguments("nonfinite-angle")]
    [Arguments("too-few-samples")]
    public async Task Should_match_pinned_planar_plane_angles_and_sample_order(string key)
    {
        var native = await Read(key);
        var reference = Planar(native.GetProperty("reference"));
        var plane = new FacetCurvePlane2d(Planar(native.GetProperty("origin")), new Vector2d(reference.X, reference.Y));
        var point = Planar(native.GetProperty("probe"));
        var sides = native.GetProperty("sides").GetInt32();
        var radius = native.GetProperty("radius").GetDouble();
        await CheckPoint(plane.Transform(Planar(native.GetProperty("local"))), Planar(native.GetProperty("image")));
        await Assert.That(plane.GetAngle(point)).IsEqualTo(native.GetProperty("angle").GetDouble()).Within(1e-12);
        await Assert.That(plane.ResolveTrim(null, point)!.Value).IsEqualTo(native.GetProperty("trimAngle").GetDouble()).Within(1e-12);
        await Assert.That(plane.ResolveTrim(native.GetProperty("parameterTrim").GetDouble(), point)).IsEqualTo(.25);
        await Assert.That(plane.ResolveTrim(null, null)).IsNull();
        await CheckPoints(plane.SampleArc(radius, Number(native.GetProperty("from")), Number(native.GetProperty("to")),
            native.GetProperty("forward").GetBoolean(), sides), native.GetProperty("points"));
        await CheckPoints(plane.SampleCircle(radius, sides), native.GetProperty("circle"));
    }

    [Test]
    [Arguments("inclined-plane")]
    [Arguments("parallel-reference")]
    [Arguments("fallback-plane")]
    public async Task Should_match_pinned_spatial_sampling_and_projection(string key)
    {
        var native = await Read(key);
        var plane = new FacetCurvePlane3d(Spatial(native.GetProperty("origin")),
            Direction(native.GetProperty("normal")), Direction(native.GetProperty("reference")));
        var point = Spatial(native.GetProperty("probe"));
        var sides = native.GetProperty("sides").GetInt32();
        var radius = native.GetProperty("radius").GetDouble();
        await CheckPoint(plane.Transform(Planar(native.GetProperty("local"))), Spatial(native.GetProperty("image")));
        await Assert.That(plane.GetAngle(point)).IsEqualTo(native.GetProperty("angle").GetDouble()).Within(1e-12);
        await Assert.That(plane.ResolveTrim(null, point)!.Value).IsEqualTo(native.GetProperty("trimAngle").GetDouble()).Within(1e-12);
        await Assert.That(plane.ResolveTrim(native.GetProperty("parameterTrim").GetDouble(), point)).IsEqualTo(-.3);
        await CheckPoints(plane.SampleArc(radius, Number(native.GetProperty("from")), Number(native.GetProperty("to")),
            native.GetProperty("forward").GetBoolean(), sides), native.GetProperty("points"));
        await CheckPoints(plane.SampleCircle(radius, sides), native.GetProperty("circle"));
    }

    [Test]
    [Arguments("counterclockwise-triple")]
    [Arguments("clockwise-major-triple")]
    [Arguments("collinear-planar")]
    [Arguments("undersampled-triple")]
    public async Task Should_match_pinned_planar_arc_through_the_ordered_triple(string key)
    {
        var native = await Read(key);
        var points = native.GetProperty("input");
        var actual = FacetCircularSampling.ArcThrough(Planar(points[0]), Planar(points[1]), Planar(points[2]), native.GetProperty("sides").GetInt32());
        await CheckPoints(actual, native.GetProperty("points"));
    }

    [Test]
    [Arguments("spatial-triple")]
    [Arguments("collinear-spatial")]
    public async Task Should_match_pinned_spatial_arc_through_the_ordered_triple(string key)
    {
        var native = await Read(key);
        var points = native.GetProperty("input");
        var actual = FacetCircularSampling.ArcThrough(Spatial(points[0]), Spatial(points[1]), Spatial(points[2]), native.GetProperty("sides").GetInt32());
        await CheckPoints(actual, native.GetProperty("points"));
    }

    private static async Task CheckPoints(IReadOnlyList<Point2d> actual, JsonElement expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < actual.Count; i++)
            await CheckPoint(actual[i], Planar(expected[i]));
    }

    private static async Task CheckPoints(IReadOnlyList<Point3d> actual, JsonElement expected)
    {
        await Assert.That(actual.Count).IsEqualTo(expected.GetArrayLength());
        for (var i = 0; i < actual.Count; i++)
            await CheckPoint(actual[i], Spatial(expected[i]));
    }

    private static async Task CheckPoint(Point2d actual, Point2d expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-11);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-11);
    }

    private static async Task CheckPoint(Point3d actual, Point3d expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-11);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-11);
        await Assert.That(actual.Z).IsEqualTo(expected.Z).Within(1e-11);
    }

    private static Vector3d? Direction(JsonElement value) =>
        value.ValueKind == JsonValueKind.Null ? null : Spatial(value).OffsetFrom(default);

    private static Point2d Planar(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble());
    private static Point3d Spatial(JsonElement p) => new(p[0].GetDouble(), p[1].GetDouble(), p[2].GetDouble());
    private static double Number(JsonElement n) => n.ValueKind == JsonValueKind.String ? double.NaN : n.GetDouble();

    private static async Task<JsonElement> Read(string key) =>
        (await SolidCoreReference.ReadRecord("facet_circular_sampling", "TEDTOOLKIT_FACET_CIRCULAR_SAMPLING_REFERENCE", key)).Record;
}
