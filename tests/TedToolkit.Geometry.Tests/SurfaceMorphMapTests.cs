using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceMorphMapTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly PlanarSurface3d Base = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly PlanarSurface3d Target = new(new(10, 0, 0), new(0, 1, 0), new(0, 0, 1));

    [Test]
    [Arguments(SurfaceMorphOffsetMode.NormalToNormal, 1, 12, 4, -1)]
    [Arguments(SurfaceMorphOffsetMode.Translate, 1, 10, 4, 1)]
    [Arguments(SurfaceMorphOffsetMode.NormalToNormal, .5, 6, 4.5, .5)]
    public async Task Should_map_normalized_axes_and_apply_the_selected_offset_and_blend(SurfaceMorphOffsetMode mode,
        double scale, double x, double y, double z)
    {
        var options = new SurfaceMorphOptions(OffsetMode: mode, Scale: scale, SwapUV: true, FlipU: true);
        var map = SurfaceOperations.CreateMorphMap(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)),
            new(-1, 2, 3, 6), new PlaneSurfaceRecord(new(10, 0, 0), new(0, 1, 0), new(0, 0, 1)), new(2, -2, 10, 2), options);
        var mapped = map.TryMapPoint(new(0, 5, 2), out var point);
        await Assert.That(mapped).IsTrue();
        await Assert.That(point.OffsetFrom(new(x, y, z)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_keep_the_residual_from_the_closest_point_on_a_skew_bounded_plane()
    {
        var skew = new PlanarSurface3d(default, new(2, 0, 0), new(1, 1, 0));
        var map = new SurfaceMorphMap(skew, Unit, Target, Unit);
        var mapped = map.TryMapPoint(new(2.8, .2, 2), out var point);
        await Assert.That(mapped).IsTrue();
        await Assert.That(point.OffsetFrom(new(12.3, .7, .5)).Length).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_accept_a_scaled_projection_direction_and_refuse_a_miss()
    {
        var map = new SurfaceMorphMap(Base, Unit, Target, Unit,
            new(ProjectionDirection: new(1e150, 0, 1e150), Tolerance: 1e-8));
        var mapped = map.TryMapPoint(new(1.5, .5, 1), out var point);
        await Assert.That(mapped).IsTrue();
        await Assert.That(point.OffsetFrom(new(10 + Math.Sqrt(2), .5, .5)).Length).IsLessThan(1e-8);
        await Assert.That(map.TryMapPoint(new(4, .5, 1), out _)).IsFalse();
    }

    [Test]
    public async Task Should_map_a_bounded_spline_using_its_surface_parameters_and_report_invalid_inputs()
    {
        var baseSpline = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var target = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 3)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var map = new SurfaceMorphMap(baseSpline, Unit, target, Unit, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        var mapped = map.TryMapPoint(new(.4, .3, .5), out var point);
        await Assert.That(mapped).IsTrue();
        await Assert.That(point.OffsetFrom(new(.4, .3, .86)).Length).IsLessThan(1e-10);

        var identity = new SurfaceMorphMap(Base, Unit, Target, Unit, new(ProjectionDirection: new(1, 0, 0), Scale: 0));
        var outside = new Point3d(7, 9, 3);
        await Assert.That(identity.TryMapPoint(outside, out var unchanged)).IsTrue();
        await Assert.That(unchanged).IsEqualTo(outside);
        await Assert.That(identity.TryMapPoint(new(double.NaN, 0, 1), out _)).IsFalse();
        Action invalid = () => _ = new SurfaceMorphMap(Base, Unit, Target, Unit, new(ProjectionDirection: default(Vector3d)));
        await Assert.That(invalid).Throws<ArgumentException>();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_one_affine_transform_only_for_boxes_inside_the_unclamped_plane_charts(bool directional)
    {
        var domain = new Bounds2d(-1, -1, 3, 3);
        var map = new SurfaceMorphMap(Base, domain, Target, domain, new(
            ProjectionDirection: directional ? new Vector3d(.1, 0, 1) : null,
            Scale: .75, SwapUV: true, FlipV: true));
        var bounds = new Bounds3d(.2, .3, -.4, .8, .9, .6);
        var found = map.TryGetAffineTransform(bounds, out var transform);
        await Assert.That(found).IsTrue();
        foreach (var point in new[] { bounds.Min, bounds.Midpoint, bounds.Max })
        {
            await Assert.That(map.TryMapPoint(point, out var expected)).IsTrue();
            await Assert.That(transform.Transform(point).OffsetFrom(expected).Length).IsLessThan(1e-8);
        }
        await Assert.That(map.TryGetAffineTransform(new Bounds3d(-2, 0, 0, 1, 1, 1), out _)).IsFalse();
    }

    [Test]
    public async Task Should_rotate_the_complete_portable_body_in_its_plane_pair_without_refitting_faces()
    {
        var domain = new Bounds2d(-2, -2, 4, 4);
        var map = new SurfaceMorphMap(Base, domain, Target, domain);
        var original = BrepPrimitives.CreateBox(default, 1, 2, 3);
        var found = BrepOperations.TryMorphAffine(BrepConverter.ToRecord(original), map, out var record);
        await Assert.That(found).IsTrue();
        var body = BrepConverter.ToKernel(record!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(original.Faces.Length);
        var extent = body.GetBounds(BrepBoundsMode.Tight);
        await Assert.That(extent.Min.OffsetFrom(new(10, 0, 0)).Length).IsLessThan(1e-8);
        await Assert.That(extent.Max.OffsetFrom(new(13, 1, 2)).Length).IsLessThan(1e-8);

        var clamped = new SurfaceMorphMap(Base, Unit, Target, Unit);
        await Assert.That(original.TryMorphAffine(clamped, out _)).IsFalse();
    }
}
