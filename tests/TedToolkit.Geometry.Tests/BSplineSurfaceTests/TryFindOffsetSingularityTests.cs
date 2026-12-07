namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class TryFindOffsetSingularityTests
{
    private const double Resolution = 1e-6;

    /// <summary>Compares both sides of the radius threshold on an exact rational cylinder.</summary>
    [Test]
    public async Task Should_match_collapse_and_fold_on_a_rational_cylinder()
    {
        var weight = Math.Sqrt(.5);
        var cylinder = Extrusion([new(10, 0), new(10, 10), new(0, 10)], [0, 0, 0, 1, 1, 1],
            [1, 1, weight, weight, 1, 1]);
        await Match(cylinder, "cylinder", [-9.99, -10, -10 + .5e-6, -10 - .5e-6, -10.5, 10, 25, 0]);
    }

    /// <summary>Checks the same apex radius when it lies inside a span or on the common boundary of two spans.</summary>
    [Test]
    public async Task Should_match_the_radius_of_a_parabolic_extrusion_across_knots()
    {
        var parabola = Extrusion([new(-10, 0), new(0, 10), new(10, 0)], [0, 0, 0, 1, 1, 1]);
        var twoSpans = Extrusion([new(-10, 0), new(-5, 5), new(5, 5), new(10, 0)], [0, 0, 0, .5, 1, 1, 1]);
        await Match(parabola, "parabola", [-11, 9.5, 10, 11]);
        await Match(twoSpans, "two-spline-spans", [9.5, 10, 11]);
    }

    /// <summary>Checks that the witness stays inside an authored rectangle and that invalid scales are refused.</summary>
    [Test]
    public async Task Should_respect_the_search_rectangle_and_resolution()
    {
        var parabola = Extrusion([new(-10, 0), new(0, 10), new(10, 0)], [0, 0, 0, 1, 1, 1]);
        await Match(parabola, "clipped-parabola", [11, 12, 15], new(0, .1, .3, .9));
        await Assert.That(() => parabola.TryFindOffsetSingularity(double.NaN, Resolution, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => parabola.TryFindOffsetSingularity(10, -1, out _)).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Preserves the inside limit when only one side at a shared knot supplies the radius.</summary>
    [Test]
    public async Task Should_keep_the_one_sided_witness_at_a_curvature_jump()
    {
        var surface = Extrusion([new(-10, 0), new(-5, 10), new(0, 10), new(5, 10), new(10, 10)],
            [0, 0, 0, .5, .5, 1, 1, 1]);
        await Assert.That(surface.TryFindOffsetSingularity(5, Resolution, out var site)).IsTrue();
        await Assert.That(site.Radius).IsEqualTo(5).Within(1e-10);
        await Assert.That(site.Parameters.X).IsEqualTo(.5).Within(1e-9);
        await Assert.That(site.SideU).IsEqualTo(SplineKnotSide.Left);
        await Assert.That(site.IsCollapse).IsTrue();
    }

    private static async Task Match(BSplineSurface surface, string key, double[] distances, Bounds2d? domain = null)
    {
        var reference = await SolidCoreReference.ReadObservations("offset_singularity", "TEDTOOLKIT_OFFSET_SINGULARITY_REFERENCE");
        var values = reference[key];
        await Assert.That(values.Length).IsEqualTo(2 * distances.Length);
        for (var i = 0; i < distances.Length; i++)
        {
            var d = distances[i];
            var found = surface.TryFindOffsetSingularity(d, Resolution, out var site, domain);
            await Assert.That(found ? site.IsCollapse ? 1d : 2d : 0d).IsEqualTo(values[2 * i]).Because($"{key} at {d}");
            if (!found)
                continue;
            await Assert.That(site.Radius).IsEqualTo(values[2 * i + 1]).Within(1e-10);
            var chart = domain ?? surface.ActiveSurfaceBounds;
            await Assert.That(chart.U.Contains(site.Parameters.X) && chart.V.Contains(site.Parameters.Y)).IsTrue();
            await Assert.That(surface.TryEvaluateCurvature(site.Parameters.X, site.Parameters.Y, out var curvature,
                site.SideU, site.SideV)).IsTrue();
            var radius = d > 0 ? 1 / curvature.MaximumPrincipalCurvature : -1 / curvature.MinimumPrincipalCurvature;
            await Assert.That(site.Radius).IsEqualTo(radius).Within(1e-10);
        }
    }

    internal static BSplineSurface Extrusion(Point2d[] profile, double[] knots, double[]? weights = null) =>
        new(2, 1, profile.SelectMany(p => new[] { new Point3d(p.X, p.Y, 0), new Point3d(p.X, p.Y, 20) }).ToArray(),
            knots, [0, 0, 1, 1], weights ?? []);
}
