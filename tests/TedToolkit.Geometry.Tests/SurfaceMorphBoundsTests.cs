namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceMorphBoundsTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly PlanarSurface3d Base = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly BSplineSurface Parabola = new(2, 1,
        [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    [Test]
    [Arguments(false, 1d)]
    [Arguments(true, -.75)]
    public async Task Should_enclose_the_nonlinear_image_and_analytic_jacobian(bool swapAndFlip, double scale)
    {
        var map = new SurfaceMorphMap(Base, Unit, Parabola, Unit, new(OffsetMode: SurfaceMorphOffsetMode.Translate,
            Scale: scale, SwapUV: swapAndFlip, FlipU: swapAndFlip));
        var box = new Bounds3d(.31, .44, -.2, .52, .59, .2);
        await Assert.That(map.TryEncloseMappedBounds(box, out var mapped)).IsTrue();
        await Assert.That(map.TryEncloseJacobian(box, out var jacobian)).IsTrue();
        for (var i = 0; i <= 4; i++)
        for (var j = 0; j <= 4; j++)
        for (var k = 0; k <= 4; k++)
        {
            var point = new Point3d(box.X.Evaluate(i / 4d), box.Y.Evaluate(j / 4d), box.Z.Evaluate(k / 4d));
            var (u, v) = swapAndFlip ? (1 - point.Y, point.X) : (point.X, point.Y);
            var expected = point.Along(new(u - point.X, v - point.Y, u * u), scale);
            await Assert.That(map.TryMapPoint(point, out var actual)).IsTrue();
            await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2e-14);
            await Assert.That(mapped.Contains(actual)).IsTrue();

            var derivativeX = swapAndFlip ? new Point3d(1 - scale, scale, 0) : new(1, 0, 2 * scale * u);
            var derivativeY = swapAndFlip ? new Point3d(-scale, 1 - scale, -2 * scale * u) : new(0, 1, 0);
            await Assert.That(jacobian.AlongX.Contains(derivativeX)).IsTrue();
            await Assert.That(jacobian.AlongY.Contains(derivativeY)).IsTrue();
            await Assert.That(jacobian.AlongZ.Contains(new(0, 0, 1))).IsTrue();
        }
    }

    [Test]
    public async Task Should_bound_distances_carried_along_varying_spline_normals()
    {
        var map = new SurfaceMorphMap(Base, Unit, Parabola, Unit);
        var box = new Bounds3d(.41, .43, .2, .48, .52, .3);
        await Assert.That(map.TryEncloseMappedBounds(box, out var mapped)).IsTrue();
        await Assert.That(map.TryEncloseJacobian(box, out _)).IsFalse();
        for (var i = 0; i <= 8; i++)
        {
            var point = new Point3d(box.X.Evaluate(i / 8d), box.Y.Evaluate(i / 8d), box.Z.Evaluate((8 - i) / 8d));
            await Assert.That(map.TryMapPoint(point, out var actual)).IsTrue();
            await Assert.That(mapped.Contains(actual)).IsTrue();
        }
    }

    [Test]
    public async Task Should_enclose_directed_plane_morphs_and_refuse_boxes_crossing_the_clamp()
    {
        var target = new PlanarSurface3d(new(1, 2, 3), new(0, 1, 0), new(0, 0, 1));
        var map = new SurfaceMorphMap(Base, Unit, target, Unit, new(ProjectionDirection: new(.2, -.1, 1)));
        var box = new Bounds3d(.25, .36, -.2, .65, .68, .22);
        await Assert.That(map.TryEncloseMappedBounds(box, out var mapped)).IsTrue();
        await Assert.That(map.TryEncloseJacobian(box, out var jacobian)).IsTrue();
        await Assert.That(map.TryGetAffineTransform(box, out var affine)).IsTrue();
        await Assert.That(mapped.Contains(affine.Transform(box.Midpoint))).IsTrue();
        await Assert.That(jacobian.AlongX.Contains(affine.Transform(new Vector3d(1, 0, 0)).AsPoint())).IsTrue();
        await Assert.That(jacobian.AlongY.Contains(affine.Transform(new Vector3d(0, 1, 0)).AsPoint())).IsTrue();
        await Assert.That(jacobian.AlongZ.Contains(affine.Transform(new Vector3d(0, 0, 1)).AsPoint())).IsTrue();

        var outside = new Bounds3d(-.2, .36, -.2, .65, .68, .22);
        await Assert.That(map.TryEncloseMappedBounds(outside, out _)).IsFalse();
        await Assert.That(map.TryEncloseJacobian(outside, out _)).IsFalse();
    }

    [Test]
    public async Task Should_allow_a_point_enclosure_across_a_target_kink_but_refuse_a_jacobian()
    {
        var target = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var map = new SurfaceMorphMap(Base, Unit, target, Unit, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        var crossing = new Bounds3d(.4, .3, 0, .6, .6, 0);
        var smooth = new Bounds3d(.52, .4, 0, .6, .6, 0);
        await Assert.That(map.TryEncloseMappedBounds(crossing, out var mapped)).IsTrue();
        await Assert.That(mapped.Contains(new(.4, .3, 0))).IsTrue();
        await Assert.That(mapped.Contains(new(.6, .6, .2))).IsTrue();
        await Assert.That(map.TryEncloseJacobian(crossing, out _)).IsFalse();
        await Assert.That(map.TryEncloseJacobian(smooth, out var jacobian)).IsTrue();
        await Assert.That(jacobian.AlongX.Contains(new(1, 0, 2))).IsTrue();
    }
}
