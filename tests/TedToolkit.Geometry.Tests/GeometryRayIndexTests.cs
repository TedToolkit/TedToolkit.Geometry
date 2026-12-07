namespace TedToolkit.Geometry.Tests;

internal sealed class GeometryRayIndexTests
{
    private static readonly Bounds3d Scene = new(-1, -1, -1, 3, 2, 4);
    private static readonly VoxelIndex Cells = new(3, 4, 5);
    private static readonly Vector3d Down = new(0, 0, -1);

    [Test]
    [Arguments("spline", .35, 3, -1, double.PositiveInfinity)]
    [Arguments("polygon", .35, 0, 1, double.PositiveInfinity)]
    [Arguments("outside-spline", 1.5, 3, -1, double.PositiveInfinity)]
    [Arguments("skip-spline", .35, 3, -1, double.PositiveInfinity)]
    [Arguments("skip-polygon", .35, 0, 1, double.PositiveInfinity)]
    [Arguments("short", .35, 3, -1, .75)]
    [Arguments("miss", 2.5, 3, -1, double.PositiveInfinity)]
    [Arguments("any-polygon", 1.5, 3, -1, double.PositiveInfinity)]
    [Arguments("any-spline", .35, 3, -1, double.PositiveInfinity)]
    public async Task Should_match_native_mixed_voxel_contacts(string name, double x, double z, double dz, double limit)
    {
        var expected = (await Native())[$"mix-{name}"];
        var excluded = name switch { "skip-spline" => 0, "skip-polygon" => 1, _ => (int?)null };
        var index = new GeometryRayIndex<string>(Scene, Cells, PlanePatches(), [PolygonAt(1)]);
        var result = index.FindHit(new(x, .6, z), new(0, 0, dz), limit,
            tolerance: 1e-8, anyHit: name.StartsWith("any-", StringComparison.Ordinal), excludedElementIndex: excluded);
        var kind = (int)expected[0];
        await Assert.That(result.HasValue).IsEqualTo(kind != 0);
        if (result is not { } hit)
            return;
        await Assert.That(hit.Owner).IsEqualTo(kind == 1 ? "spline" : "polygon");
        await Assert.That(hit.ElementIndex).IsEqualTo(kind - 1);
        await Assert.That(hit.Distance).IsEqualTo(expected[1]).Within(1e-10);
        await Assert.That(hit.Point.OffsetFrom(new(expected[2], expected[3], expected[4])).Length).IsLessThan(1e-10);
        await Assert.That(hit.Normal.Subtract(new(expected[5], expected[6], expected[7])).Length).IsLessThan(1e-10);
        await Assert.That(hit.SurfaceParameters.HasValue).IsEqualTo(kind == 1);
        if (hit.SurfaceParameters is { } uv)
            await Assert.That(uv.DistanceTo(new(expected[8], expected[9]))).IsLessThan(1e-10);
    }

    [Test]
    [Arguments("inside", .25, .3)]
    [Arguments("hole", .5, .5)]
    [Arguments("hole-rim", .42, .5)]
    [Arguments("outer-rim", .08, .3)]
    [Arguments("outside", .04, .3)]
    public async Task Should_match_native_face_trim_acceptance_after_prepared_ray_search(string name, double u, double v)
    {
        var expected = (await Native())[$"trim-{name}"];
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var face = new BrepFaceId(0);
        var index = body.CreateFaceRayIndex(Scene, Cells, [face, face]);
        var result = index.FindHit(new(u, v, 3), Down, tolerance: 1e-9, acceptSurface: static (_, _) => true);
        await Assert.That(result.HasValue).IsEqualTo(expected[0] == 1);
        if (result is not { } hit)
            return;
        await Assert.That(hit.Owner).IsEqualTo(face);
        await Assert.That(hit.ElementIndex).IsEqualTo(0);
        await Assert.That(hit.SurfaceParameters!.Value.DistanceTo(new(expected[1], expected[2]))).IsLessThan(1e-8);
        await Assert.That(hit.Point.OffsetFrom(new(expected[3], expected[4], expected[5])).Length).IsLessThan(1e-8);
        await Assert.That(index.FindHit(new(u, v, 3), Down, acceptSurface: static (_, _) => false)).IsNull();
    }

    [Test]
    public async Task Should_allow_early_termination_and_keep_nearest_mode_accurate_with_broad_boxes()
    {
        var patches = PlanePatches();
        var original = patches[0];
        patches[0] = new(original.Bounds.Include(new(.5, .5, 3.2)), original.Value);
        PolygonRayFace<string>[] polygons = [PolygonAt(2.5)];
        var index = new GeometryRayIndex<string>(Scene, Cells, patches, polygons);
        patches[0] = default;
        polygons[0] = default;
        var origin = new Point3d(.3, .4, 3);
        await Assert.That(index.FindHit(origin, Down)!.Value.Owner).IsEqualTo("polygon");
        await Assert.That(index.FindHit(origin, Down, anyHit: true)!.Value.Owner).IsEqualTo("spline");
        await Assert.That(index.FindHit(origin, Down, anyHit: true, acceptSurface: static (_, _) => false)!.Value.Owner)
            .IsEqualTo("polygon");
    }

    private static VoxelGridElement<SurfaceGridPatch<string>>[] PlanePatches()
    {
        var plane = new BSplineSurface(1, 1, [new(0, 0, 2), new(0, 1, 2), new(1, 0, 2), new(1, 1, 2)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        return SurfaceGridPatch<string>.ExpandHierarchy("spline", plane, plane.CreateSubdivisionTree(), 1e-4);
    }

    private static PolygonRayFace<string> PolygonAt(double z) =>
        new("polygon", new([new(0, 0, z), new(2, 0, z), new(2, 1, z), new(0, 1, z)]));

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("geometry_ray_index", "TEDTOOLKIT_GEOMETRY_RAY_INDEX_REFERENCE");
}
