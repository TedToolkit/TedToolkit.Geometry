namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed partial class ControlNetPointSeedTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    /// <summary>Compares triangle coordinates, distances, net confidence, and leg refinement with SolidCore.</summary>
    [Test]
    [Arguments("affine")]
    [Arguments("clipped")]
    [Arguments("skew")]
    [Arguments("collapsed")]
    [Arguments("folded")]
    [Arguments("coincident")]
    [Arguments("rational")]
    public async Task Should_match_triangle_and_leg_starts(string scenario)
    {
        var reference = await Reference();
        var expected = reference[scenario];
        var (surface, target, bounds, u, v) = MakeCase(scenario);
        var seed = surface.ReadControlNetPointSeed(target, bounds);
        var leg = surface.RefineControlNetPointSeed(target, u, v);
        await Assert.That(seed.Parameters.OffsetFrom(new(expected[0], expected[1])).Length).IsLessThan(1e-12);
        await Assert.That(seed.IndexU).IsEqualTo((int)expected[2]);
        await Assert.That(seed.IndexV).IsEqualTo((int)expected[3]);
        await Assert.That(seed.Distance).IsEqualTo(expected[4]).Within(1e-12);
        await Assert.That(seed.AverageSpacing).IsEqualTo(expected[5]).Within(1e-12);
        await Assert.That(seed.IsSuspicious).IsEqualTo(expected[6] != 0);
        await Assert.That(leg.OffsetFrom(new(expected[7], expected[8])).Length).IsLessThan(1e-12);
    }

    /// <summary>Replays both seam directions and keeps an interior index unchanged.</summary>
    [Test]
    [Arguments("seam-high", 0, 0, 0d, -.6)]
    [Arguments("seam-low", 3, 1, .6, .6)]
    [Arguments("seam-interior", 1, 1, .6, .6)]
    public async Task Should_prefer_the_seam_side_facing_the_target(string name, int u, int v, double x, double y)
    {
        var expected = (await Reference())[name];
        var ring = MakeSurface(3, 1, (i, j) => i switch
        {
            1 => new(0, 1, j),
            2 => new(-1, 0, j),
            _ => new(1, 0, j),
        });
        var actual = ring.ChooseControlNetSeam(u, v, new(x, y, 0));
        await Assert.That(actual).IsEqualTo(((int)expected[0], (int)expected[1]));
    }

    /// <summary>Finds both rational fold contacts and preserves the surviving root after clipping out one branch.</summary>
    [Test]
    public async Task Should_keep_both_global_contacts_when_the_initial_guess_favors_one_branch()
    {
        var reference = await Reference();
        var surface = RationalFold();
        var target = new Point3d(.625, .4, 0);
        var domain = new Bounds2d(.5, 0, 1, 1);
        var options = new SurfacePointSearchOptions(SurfacePointQuery.Intersect, 1e-8);
        var whole = surface.SolvePoint(target, options);
        var clipped = surface.SolvePoint(target, options, domain);
        await Assert.That(whole.Length).IsEqualTo(2);
        await Assert.That(clipped.Length).IsEqualTo(1);
        await Compare(whole[0], reference["global"]);
        await Compare(whole[1], reference["global-clipped"]);
        await Compare(clipped[0], reference["global-clipped"]);
        await Assert.That(surface.TryDropPoint(target, out var preferred, preferredParameters: new(.9, .4))).IsTrue();
        await Assert.That(preferred.HasMultipleSolutions).IsTrue();
        await Assert.That(preferred.Parameters.OffsetFrom(clipped[0].Parameters.Min).Length).IsLessThan(1e-8);

        static async Task Compare(SurfacePointSolution actual, double[] expected)
        {
            await Assert.That(expected[0]).IsEqualTo(1d);
            await Assert.That(actual.IsRange).IsFalse();
            await Assert.That(actual.Parameters.Min.OffsetFrom(new(expected[1], expected[2])).Length).IsLessThan(1e-8);
            await Assert.That(actual.Point.OffsetFrom(new(expected[3], expected[4], expected[5])).Length).IsLessThan(1e-8);
            await Assert.That(actual.Distance).IsEqualTo(expected[6]).Within(1e-8);
        }
    }

    /// <summary>Keeps normalized triangle and leg calculations finite well beyond the squared-distance range.</summary>
    [Test]
    public async Task Should_keep_the_seed_finite_for_a_large_model()
    {
        const double scale = 1e160;
        var surface = MakeSurface(1, 1, (i, j) => new(scale * i, scale * j, 0));
        var seed = surface.ReadControlNetPointSeed(new(.25 * scale, .75 * scale, 2 * scale), Unit);
        await Assert.That(seed.Parameters.OffsetFrom(new(.25, .75)).Length).IsLessThan(1e-12);
        await Assert.That(seed.Distance / scale).IsEqualTo(2d).Within(1e-12);
        await Assert.That(seed.AverageSpacing / scale).IsEqualTo(1d).Within(1e-12);
    }

    private static (BSplineSurface Surface, Point3d Target, Bounds2d Bounds, int U, int V) MakeCase(string scenario) =>
        scenario switch
        {
            "affine" => (MakeSurface(1, 1, (i, j) => new(i, j, 0)), new(.25, .75, 2), Unit, 0, 0),
            "clipped" => (MakeSurface(1, 1, (i, j) => new(i, j, 0)), new(.25, .75, 2), new(.3, .2, .7, .6), 0, 0),
            "skew" => (MakeSurface(1, 1, (i, j) => new(i + .9 * j, .1 * j, 0)), new(1.15, -.1, .4), Unit, 1, 0),
            "collapsed" => (MakeSurface(1, 1, (i, _) => new(2 * i, 0, 0)), new(.5, .3, .4), Unit, 0, 0),
            "folded" => (MakeSurface(2, 2, (i, j) => new(i == 2 && j == 1 ? 0 : i, j, 0)),
                new(.25, .25, 1), Unit, 1, 1),
            "coincident" => (MakeSurface(2, 2, (i, j) => new(i == 1 && j == 1 ? 0 : i, j, 0)),
                new(.3, 1.25, 1), Unit, 1, 1),
            "rational" => (RationalFold(), new(.625, .4, .3), Unit, 1, 0),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };

    private static BSplineSurface RationalFold() =>
        MakeSurface(2, 1, (i, j) => new(i == 1 ? -1 : 1, j, 0), [1, 1, .6, .6, 1, 1]);

    private static BSplineSurface MakeSurface(int degreeU, int degreeV, Func<int, int, Point3d> point,
        ReadOnlySpan<double> weights = default)
    {
        var controls = new Point3d[(degreeU + 1) * (degreeV + 1)];
        for (var i = 0; i <= degreeU; i++)
        for (var j = 0; j <= degreeV; j++)
            controls[i * (degreeV + 1) + j] = point(i, j);
        return new(degreeU, degreeV, controls, Knots(degreeU), Knots(degreeV), weights);

        static double[] Knots(int degree)
        {
            var knots = new double[2 * (degree + 1)];
            knots.AsSpan(degree + 1).Fill(1);
            return knots;
        }
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("surface_control_net_seeds", "TEDTOOLKIT_SURFACE_CONTROL_NET_SEEDS_REFERENCE");
}
