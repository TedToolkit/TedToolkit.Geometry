namespace TedToolkit.Geometry.Tests;

internal sealed class SeededSurfaceRayTests
{
    private static readonly Bounds3d Scene = new(-2, -1, -1, 3, 2, 4);
    private static readonly Bounds2d Chart = new(0, 0, 1, 1);
    private static readonly VoxelIndex Cells = new(3, 4, 5);
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Down = new(0, 0, -1);
    private static readonly SurfaceRaySearchOptions Seeded = new(SurfaceRaySearchMode.Seeded, 1e-12);

    [Test]
    [Arguments("head-on")]
    [Arguments("from-below")]
    [Arguments("short")]
    [Arguments("coplanar")]
    [Arguments("outside-oriented-box")]
    [Arguments("inside-oriented-box")]
    [Arguments("nearest-shallow")]
    [Arguments("reverse-shallow")]
    [Arguments("after-first-root")]
    [Arguments("limit-between-roots")]
    [Arguments("closely-spaced")]
    [Arguments("shallow-miss")]
    public async Task Should_match_native_seeded_patch_ray(string name)
    {
        var expected = (await Native())[name];
        var (surface, origin, direction, limit) = SceneFor(name);
        var grid = new VoxelGrid3d<SurfaceGridPatch<int>>(Scene, Cells.X, Cells.Y, Cells.Z, Patches(surface));
        var result = grid.FindNearestSurfaceHit(origin, direction, limit, tolerance: 1e-7, search: Seeded);
        await Assert.That(result.HasValue).IsEqualTo(expected[0] == 1);
        if (result is not { } hit)
            return;
        await Assert.That(hit.Owner).IsEqualTo(7);
        await Assert.That(hit.ElementIndex).IsEqualTo(0);
        await Assert.That(hit.Distance).IsEqualTo(expected[1]).Within(5e-9);
        await Assert.That(hit.SurfaceParameters.DistanceTo(new(expected[2], expected[3]))).IsLessThan(5e-9);
        await Assert.That(hit.Point.OffsetFrom(new(expected[4], expected[5], expected[6])).Length).IsLessThan(5e-9);
        await Assert.That(hit.Normal.Subtract(new(expected[7], expected[8], expected[9])).Length).IsLessThan(5e-9);
    }

    [Test]
    public async Task Should_reach_the_nearer_contact_using_a_normal_section_at_the_far_contact()
    {
        var surface = Valley();
        var line = new Line3d(new(-1, .35, .01), X);
        var interval = new ParameterInterval(1, 2);
        var far = surface.FindLineContactNear(line, interval, new(.82, .4), accuracyTolerance: 1e-12)!.Value;
        await Assert.That(far.LineParameter).IsEqualTo(1.6).Within(1e-10);
        var found = SurfaceGridRayQueries.TryGetSecondRaySeed(surface, Chart, line, interval, far, out var seed);
        await Assert.That(found).IsTrue();
        await Assert.That(seed.X).IsLessThan(.5);
        var near = surface.FindLineContactNear(line, interval, seed, accuracyTolerance: 1e-12)!.Value;
        await Assert.That(near.LineParameter).IsEqualTo(1.4).Within(1e-10);
        await Assert.That(near.SurfaceParameters.DistanceTo(new(.4, .35))).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_continue_mixed_traversal_after_rejecting_a_seeded_surface_contact()
    {
        var polygon = new PolygonFace3d([new(0, 0, -.5), new(1, 0, -.5), new(1, 1, -.5), new(0, 1, -.5)]);
        var index = new GeometryRayIndex<int>(Scene, Cells, Patches(Plane()), [new(8, polygon)]);
        var origin = new Point3d(.32, .7, 2);
        var closest = index.FindHit(origin, Down.Scale(14), surfaceSearch: Seeded)!.Value;
        await Assert.That(closest.Owner).IsEqualTo(7);
        await Assert.That(closest.Distance).IsEqualTo(2);
        var rejected = index.FindHit(origin, Down, acceptSurface: static (_, _) => false, surfaceSearch: Seeded)!.Value;
        await Assert.That(rejected.Owner).IsEqualTo(8);
        await Assert.That(rejected.Distance).IsEqualTo(2.5);
        await Assert.That(rejected.SurfaceParameters).IsNull();
    }

    [Test]
    public async Task Should_apply_prepared_brep_trim_to_seeded_hits()
    {
        var body = TrimmedFaceSilhouetteTests.HoledBowl();
        var face = new BrepFaceId(0);
        var index = body.CreateFaceRayIndex(Scene, Cells, [face]);
        await Assert.That(index.FindHit(new(.5, .5, 3), Down, surfaceSearch: Seeded)).IsNull();
        var rim = index.FindHit(new(.42, .5, 3), Down, surfaceSearch: Seeded)!.Value;
        await Assert.That(rim.Owner).IsEqualTo(face);
        await Assert.That(rim.SurfaceParameters!.Value.DistanceTo(new(.42, .5))).IsLessThan(1e-9);
        await Assert.That(rim.Point.Z).IsEqualTo(.4264).Within(1e-9);
    }

    private static (BSplineSurface Surface, Point3d Origin, Vector3d Direction, double Limit) SceneFor(string name)
    {
        var unlimited = double.PositiveInfinity;
        return name switch
        {
            "head-on" => (Plane(), new(.32, .7, 2), Down, unlimited),
            "from-below" => (Plane(), new(.32, .7, -.4), Down.Scale(-1), unlimited),
            "short" => (Plane(), new(.32, .7, 2), Down, 1.99),
            "coplanar" => (Plane(), new(.25, .35, 0), X, unlimited),
            "outside-oriented-box" => (Plane(rotated: true), new(.1, .9, 2), Down, unlimited),
            "inside-oriented-box" => (Plane(rotated: true), new(.42, .47, 2), Down, unlimited),
            "nearest-shallow" => (Valley(), new(-1, .35, .01), X, unlimited),
            "reverse-shallow" => (Valley(), new(2, .35, .01), X.Scale(-1), unlimited),
            "after-first-root" => (Valley(), new(.46, .35, .01), X, unlimited),
            "limit-between-roots" => (Valley(), new(-1, .35, .01), X, 1.5),
            "closely-spaced" => (Valley(), new(-1, .35, 1e-6), X, unlimited),
            "shallow-miss" => (Valley(), new(-1, .35, -2e-5), X, unlimited),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
    }

    private static BSplineSurface Plane(bool rotated = false) => new(1, 1, rotated
        ? [default, new(0, .1, 0), new(1, 1, 0), new(1, 1.1, 0)]
        : [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface Valley() => new(2, 1,
        [new(0, 0, .25), new(0, 1, .25), new(.5, 0, -.25), new(.5, 1, -.25), new(1, 0, .25), new(1, 1, .25)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    private static VoxelGridElement<SurfaceGridPatch<int>>[] Patches(BSplineSurface surface) =>
        SurfaceGridPatch<int>.ExpandHierarchy(7, surface, surface.CreateSubdivisionTree(), 1e-6);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("seeded_surface_rays", "TEDTOOLKIT_SEEDED_SURFACE_RAYS_REFERENCE");
}
