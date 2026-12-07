using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceMorphSurfaceTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly PlanarSurface3d Base = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly BSplineSurface Target = new(2, 1,
        [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1, 0, 1), new(1, 1, 1)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_refit_a_bounded_surface_and_certify_the_same_uv_image(bool rational)
    {
        var original = new PlanarSurface3d(new(-.3, .45, .1), new(.25, 0, .04), new(0, .2, .02))
            .CreatePatch(new(2, -1, 4, 1));
        var source = rational
            ? new BSplineSurface(1, 1, original.ControlPoints, original.KnotsU, original.KnotsV, [1, .97, 1.02, 1.01])
            : original;
        var window = new Bounds2d(2.2, -.8, 3.8, .75);
        var map = new SurfaceMorphMap(Base, Unit, Target, Unit, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        const double tolerance = 2e-4;
        var originalRecord = (SplineSurfaceRecord)SurfaceConverter.ToRecord(source);
        await Assert.That(SurfaceOperations.TryRefitMorphedSurface(map, originalRecord,
            new(window.Min.X, window.Min.Y, window.Max.X, window.Max.Y), tolerance, out var form, out var bound)).IsTrue();
        await Assert.That(bound).IsLessThanOrEqualTo(tolerance);
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(form!);
        await Assert.That(surface.ActiveSurfaceBounds).IsEqualTo(window);
        for (var i = 0; i <= 16; i++)
        for (var j = 0; j <= 16; j++)
        {
            var uv = window.Evaluate(i / 16d, j / 16d);
            var point = source.Evaluate(uv.X, uv.Y);
            var expected = new Point3d(point.X, point.Y, point.Z + point.X * point.X);
            await Assert.That(surface.Evaluate(uv.X, uv.Y).OffsetFrom(expected).Length).IsLessThanOrEqualTo(bound);
        }
    }

    [Test]
    public async Task Should_refuse_charts_crossing_projection_clamps_and_preserve_an_entire_inactive_chart()
    {
        var source = Base.CreatePatch(new(-.2, .2, .6, .7));
        var map = new SurfaceMorphMap(Base, Unit, Target, Unit, new(OffsetMode: SurfaceMorphOffsetMode.Translate));
        await Assert.That(map.TryRefitSurface(source, source.ActiveSurfaceBounds, .01, out var missing, out var missingBound))
            .IsFalse();
        await Assert.That(missing).IsNull();
        await Assert.That(missingBound).IsEqualTo(0);
        await Assert.That(() => map.TryRefitSurface(source, source.ActiveSurfaceBounds, .01, out _, out _,
            new CancellationToken(true))).Throws<OperationCanceledException>();
        var identity = new SurfaceMorphMap(Base, Unit, Target, Unit, new(Scale: 0));
        await Assert.That(identity.TryRefitSurface(source, source.ActiveSurfaceBounds, .01, out var same, out var bound)).IsTrue();
        await Assert.That(ReferenceEquals(source, same)).IsTrue();
        await Assert.That(bound).IsEqualTo(0);
    }
}
