namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceInVolumeExactSplineTests
{
    /// <summary>Compares exact image surface values and second partials with the native embedded evaluation.</summary>
    [Test]
    [Arguments("affine")]
    [Arguments("twist")]
    [Arguments("tilted")]
    [Arguments("bend")]
    [Arguments("unbend")]
    public async Task Should_extract_the_exact_spline_surface_in_the_original_chart(string name)
    {
        var map = ExactVolumeSplineFixture.Map(name);
        Span<Point3d> points = stackalloc Point3d[9];
        Span<double> weights = stackalloc double[9];
        for (var i = 0; i < 3; i++)
        for (var j = 0; j < 3; j++)
        {
            points[3 * i + j] = ExactVolumeSplineFixture.SurfaceControl(name, i, j);
            weights[3 * i + j] = 1 + .25 * i + .13 * j;
        }
        var source = new BSplineSurface(2, 2, points, [1, 1, 1, 4, 4, 4], [-1, -1, -1, 1, 1, 1], weights);
        var domain = new Bounds2d(1, -1, 4, 1);
        var surface = new SurfaceInVolume3d(source, domain, map.Volume, map.Space);
        var native = (await CurvatureSampleReference.Read())[$"exact-volume-surface-{name}"];
        await Assert.That(native[0]).IsEqualTo(name == "affine" ? 0d : 1d);
        await Assert.That(surface.TryGetExactSpline(out var spline)).IsTrue();
        var extracted = (BSplineSurface)spline!;
        await Assert.That(extracted.ActiveSurfaceBounds).IsEqualTo(domain);
        await Assert.That(extracted.Weights.SequenceEqual(source.Weights)).IsTrue();
        var partials = new Vector3d[5];
        Point2d[] samples = [new(1.3, -.6), new(2.5, 0), new(3.6, .45)];
        for (var i = 0; i < samples.Length; i++)
        {
            var point = extracted.EvaluateDerivatives(samples[i].X, samples[i].Y, 2, partials);
            await VolumeCompositionFixture.Compare(point, native, 1 + 18 * i);
            for (var part = 0; part < partials.Length; part++)
                await VolumeCompositionFixture.Compare(partials[part].AsPoint(), native, 4 + 18 * i + 3 * part);
        }
    }

    /// <summary>Preserves a sub-rectangle when extracting the twisted image of a flat patch.</summary>
    [Test]
    public async Task Should_retain_the_requested_sub_rectangle()
    {
        var source = new BSplineSurface(1, 1, [new(1, 0, 2), new(1, 1, 2), new(2, 0, 2), new(2, 1, 2)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var domain = new Bounds2d(.2, .1, .9, .5);
        var surface = new SurfaceInVolume3d(source, domain, new TwistVolume(Frame3d.Identity, 7));
        await Assert.That(surface.TryGetExactSpline(out var spline)).IsTrue();
        var image = (BSplineSurface)spline!;
        await Assert.That(image.ActiveSurfaceBounds).IsEqualTo(domain);
        await Assert.That(image.Evaluate(.5, .4).OffsetFrom(surface.Evaluate(.5, .4)).Length).IsLessThan(2e-13);
    }

    /// <summary>Uses the same inward tangent on an extracted trim ending at a source knot.</summary>
    [Test]
    public async Task Should_keep_the_interior_derivative_at_a_trimmed_knot()
    {
        var source = new BSplineSurface(1, 1, [new(1, 0, 2), new(1, 1, 2), new(2, 0, 2), new(2, 1, 2),
            new(2, 1, 2), new(2, 2, 2)], [0, 0, 1, 2, 2], [0, 0, 1, 1]);
        var domain = new Bounds2d(0, 0, 1, 1);
        var surface = new SurfaceInVolume3d(source, domain, new TwistVolume(Frame3d.Identity, 7));
        await Assert.That(surface.TryGetExactSpline(out var spline)).IsTrue();
        var reference = surface.EvaluateWithDerivatives(1, .4);
        var actual = spline!.EvaluateWithDerivatives(1, .4);
        await Assert.That(actual.DerivativeU.Subtract(reference.DerivativeU).Length).IsLessThan(2e-13);
    }
}
