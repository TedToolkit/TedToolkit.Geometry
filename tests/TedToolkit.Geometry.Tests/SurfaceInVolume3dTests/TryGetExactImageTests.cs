namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceInVolumeExactImageTests
{
    /// <summary>Compares the bend geometry and checks that a shifted axial interval is retained in the cylinder chart.</summary>
    [Test]
    [Arguments("bend-cylinder", 0d)]
    [Arguments("bend-cylinder-shift", -1.25)]
    public async Task Should_keep_the_radius_sweep_and_axial_offset(string scenario, double height)
    {
        var source = new PlanarSurface3d(new(2.2, 0, 0), new(0, 1, 0), new(0, 0, 1));
        var domain = new Bounds2d(.5, height, 3.25, height + 2.5);
        var embedded = new SurfaceInVolume3d(source, domain, new BendVolume(Frame3d.Identity, 2.5, 1e-4));
        var native = (await CurvatureSampleReference.Read())[$"analytic-volume-{scenario}"];
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(embedded.TryGetExactImage(out var image)).IsTrue();
        await Assert.That(image!.IsReversed).IsFalse();
        var cylinder = (CylinderSurface3d)image.Surface;
        await Assert.That(cylinder.Radius).IsEqualTo(2.2).Within(2e-13);
        await Assert.That(image.Domain.Min.Y).IsEqualTo(height).Within(2e-13);
        await Assert.That(image.Domain.Max.Y).IsEqualTo(height + 2.5).Within(2e-13);
        for (var i = 0; i < 5; i++)
        {
            var at = 1 + 6 * i;
            var theta = native[at + 1] / 2.5;
            var z = native[at + 2];
            await Assert.That(image.Domain.Contains(new(theta, z), 2e-12)).IsTrue();
            await VolumeCompositionFixture.Compare(cylinder.Evaluate(theta, z), native, at + 3);
        }
        if (scenario == "bend-cylinder-shift")
            await Assert.That(native[33]).IsGreaterThan(image.Domain.Min.Y);
    }

    /// <summary>Checks that a coaxial cylindrical rectangle opens to a plane with its angular length and height intact.</summary>
    [Test]
    public async Task Should_open_the_cylinder_into_a_plane()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 2.2);
        var source = new SurfaceInVolume3d(cylinder, new(.35, 0, 1.2, 2.5), new UnbendVolume(Frame3d.Identity, 2.5, 1e-4));
        var native = (await CurvatureSampleReference.Read())["analytic-volume-unbend-plane"];
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(source.TryGetExactImage(out var image)).IsTrue();
        var plane = (PlanarSurface3d)image!.Surface;
        await Assert.That(image.IsReversed).IsFalse();
        await Assert.That(image.Domain.Width).IsEqualTo(2.5 * (1.2 - .35)).Within(2e-12);
        for (var i = 0; i < 5; i++)
        {
            var at = 4 + 6 * i;
            await Assert.That(image.Domain.Contains(new(native[at + 1], native[at + 2]), 2e-12)).IsTrue();
            await VolumeCompositionFixture.Compare(plane.Evaluate(native[at + 1], native[at + 2]), native, at);
            var exactAt = 31 + 3 * i;
            await Assert.That(image.Domain.Contains(new(native[exactAt + 1], native[exactAt + 2]), 2e-12)).IsTrue();
        }
    }

    /// <summary>Retains the inherited orientation through a swapped bend chart and its inverse unbend.</summary>
    [Test]
    public async Task Should_round_trip_the_rectangular_image_with_reversed_normal()
    {
        var source = new PlanarSurface3d(new(2.2, 0, 0), new(0, 0, 1), new(0, 1, 0));
        var domain = new Bounds2d(-1.25, .5, 2, 3.25);
        var affine = new AffineVolume(Transform3d.Identity.Translate(new(0, .25, 0)));
        var bend = new BendVolume(Frame3d.Identity, 2.5);
        var unbend = new UnbendVolume(Frame3d.Identity, 2.5);
        var embedded = new SurfaceInVolume3d(source, domain, affine.Then(bend).Then(unbend));
        await Assert.That(embedded.TryGetExactImage(out var image)).IsTrue();
        await Assert.That(image!.IsReversed).IsTrue();
        await Assert.That(image.Surface is PlanarSurface3d).IsTrue();
        await Assert.That(image.Domain.Min.X).IsEqualTo(.75).Within(2e-13);
        await Assert.That(image.Domain.Max.X).IsEqualTo(3.5).Within(2e-13);
        await Assert.That(image.Domain.Min.Y).IsEqualTo(-1.25).Within(2e-13);
        await Assert.That(image.Domain.Max.Y).IsEqualTo(2d).Within(2e-13);
        var vertex = image.Surface.Evaluate(1, -.75);
        await Assert.That(vertex.OffsetFrom(affine.Evaluate(source.Evaluate(-.75, .75))).Length).IsLessThan(2e-13);
    }

    /// <summary>Refuses a skew patch whose cylindrical image needs boundary trims in the new chart.</summary>
    [Test]
    public async Task Should_refuse_a_nonrectangular_cylinder_image()
    {
        var source = new PlanarSurface3d(new(2.2, 0, 0), new(0, 1, .25), new(0, 0, 1));
        var embedded = new SurfaceInVolume3d(source, new(.5, 0, 3.25, 2.5), new BendVolume(Frame3d.Identity, 2.5));
        await Assert.That(embedded.TryGetExactImage(out var image)).IsFalse();
        await Assert.That(image).IsNull();
    }
}
