namespace TedToolkit.Geometry.Tests;

internal sealed class PolygonRayGridTests
{
    private static readonly Bounds3d Scene = new(0, 0, 0, 10, 10, 10);
    private static readonly Vector3d Down = new(0, 0, -1);

    [Test]
    [Arguments("inside", 2.5, 5)]
    [Arguments("notch", 5, 5)]
    [Arguments("hole", 3.2, 3.2)]
    [Arguments("hole-edge", 3, 3.2)]
    [Arguments("outer-edge", 2, 4)]
    [Arguments("notch-corner", 4, 4)]
    [Arguments("loop-vertex", 3, 3)]
    [Arguments("tolerant-edge", 2 - 4e-6, 4)]
    [Arguments("outside-edge", 2 - 3e-5, 4)]
    public async Task Should_match_native_containment_of_a_concave_holed_face(string name, double x, double y)
    {
        var native = await Native();
        await Assert.That(UpperFace().Contains(new(x, y, 6))).IsEqualTo(native[$"contains-{name}"][0] == 1);
    }

    [Test]
    [Arguments("nearest", 2.5, 5, 9.5, double.PositiveInfinity)]
    [Arguments("behind", 2.5, 5, 4, double.PositiveInfinity)]
    [Arguments("short", 2.5, 5, 9.5, 3)]
    [Arguments("at-limit", 2.5, 5, 9.5, 3.5)]
    [Arguments("outside", 9, 5, 9.5, double.PositiveInfinity)]
    [Arguments("parallel", .5, 5, 4, double.PositiveInfinity)]
    [Arguments("notch", 5, 5, 9.5, double.PositiveInfinity)]
    [Arguments("hole", 3.2, 3.2, 9.5, double.PositiveInfinity)]
    [Arguments("hole-edge", 3, 3.2, 9.5, double.PositiveInfinity)]
    [Arguments("reversed", 8.5, 3, 9.5, double.PositiveInfinity)]
    [Arguments("any", 2.5, 5, 4, double.PositiveInfinity)]
    public async Task Should_match_the_native_polygon_ray_hit(string name, double x, double y, double z, double max)
    {
        var native = await Native();
        var expected = native[$"ray-{name}"];
        var direction = name == "parallel" ? new Vector3d(1, 0, 0) : Down;
        var actual = MakeIndex().FindHit(new(x, y, z), direction, max, anyHit: name == "any");
        await Assert.That(actual.HasValue).IsEqualTo(expected[0] == 1);
        if (actual is not { } hit)
            return;
        await Assert.That(hit.Owner).IsEqualTo($"face-{expected[1]:0}");
        await Assert.That(hit.FaceIndex).IsEqualTo((int)expected[1]);
        await Assert.That(hit.Distance).IsEqualTo(expected[2]).Within(1e-12);
        await Assert.That(hit.Point.OffsetFrom(new(expected[3], expected[4], expected[5])).Length).IsLessThan(1e-12);
        await Assert.That(hit.Normal.Subtract(new(expected[6], expected[7], expected[8])).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_keep_model_distance_for_nonunit_rays_into_a_translated_tilted_face()
    {
        var anchor = new Point3d(9e8, -4e8, 8e8);
        var x = new Vector3d(1, 0, 1);
        var y = new Vector3d(0, 1, 1);
        var face = new PolygonFace3d([anchor, anchor.Along(x, 4), anchor.Along(x.Add(y), 4), anchor.Along(y, 4)]);
        var point = anchor.Along(x.Add(y), 2);
        var normal = new Vector3d(-1 / Math.Sqrt(3), -1 / Math.Sqrt(3), 1 / Math.Sqrt(3));
        var index = new PolygonRayIndex<int>(face.Bounds.Expand(20), new(5, 4, 3), [new(17, face)]);
        var from = point.Along(normal, -7.5);
        var hit = index.FindHit(from, normal.Scale(11))!.Value;
        await Assert.That(hit.Owner).IsEqualTo(17);
        await Assert.That(hit.Distance).IsEqualTo(7.5).Within(2e-7);
        await Assert.That(hit.Point.OffsetFrom(point).Length).IsLessThan(2e-7);
        await Assert.That(hit.Normal.Subtract(normal).Length).IsLessThan(1e-12);
        await Assert.That(face.Contains(point.Along(normal, 1e-3))).IsFalse();
    }

    [Test]
    public async Task Should_snapshot_input_and_keep_the_first_equal_hit()
    {
        Point3d[] vertices = [new(1, 1, 4), new(4, 1, 4), new(4, 4, 4), new(1, 4, 4)];
        var face = new PolygonFace3d(vertices, tolerance: 0);
        PolygonRayFace<string>[] registrations = [new("first", face), new("second", face)];
        var index = new PolygonRayIndex<string>(Scene, new(3, 3, 3), registrations);
        vertices[0] = new(100, 0, 0);
        registrations[0] = new("replacement", face);
        var onFace = new Point3d(2, 2, 4);
        await Assert.That(face.Contains(onFace)).IsTrue();
        var hit = index.FindHit(onFace, Down)!.Value;
        await Assert.That(hit.Owner).IsEqualTo("first");
        await Assert.That(hit.Distance).IsEqualTo(0);
        await Assert.That(index.FindHit(onFace, Down, 0)).IsNull();
        await Assert.That(index.FindHit(onFace, new(1, 0, 0))).IsNull();
    }

    [Test]
    public async Task Should_reject_invalid_loops_and_incomplete_registration_bounds()
    {
        await Assert.That(() => new PolygonFace3d([new(1, 1, 0), new(2, 2, 0), new(3, 3, 0)]))
            .Throws<ArgumentException>();
        await Assert.That(() => new PolygonFace3d([new(0, 0, 0), new(1, 0, 0), new(1, 1, 1), new(0, 1, 0)]))
            .Throws<ArgumentException>();
        await Assert.That(() => new PolygonRayIndex<int>(new(0, 0, 0, 8, 8, 8), new(2, 2, 2), [new(3, UpperFace())]))
            .Throws<ArgumentException>();
    }

    private static PolygonFace3d UpperFace() => new(
        [new(2, 2, 6), new(8, 2, 6), new(8, 4, 6), new(4, 4, 6), new(4, 8, 6), new(2, 8, 6)],
        [new Point3d[] { new(3, 3, 6), new(3, 3.5, 6), new(3.5, 3.5, 6), new(3.5, 3, 6) }]);

    private static PolygonRayIndex<string> MakeIndex() => new(Scene, new(2, 2, 2),
        [
            new("face-0", new([new(2, 2, 2), new(8, 2, 2), new(8, 8, 2), new(2, 8, 2)])),
            new("face-1", UpperFace()),
            new("face-2", new([new(8, 2, 8), new(8, 4, 8), new(9, 4, 8), new(9, 2, 8)])),
        ]);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("polygon_ray_grid", "TEDTOOLKIT_POLYGON_RAY_GRID_REFERENCE");
}
