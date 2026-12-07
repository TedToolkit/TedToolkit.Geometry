namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed partial class ControlNetPointSeedTests
{
    /// <summary>Matches the signed control seed and the final bounded support for both direction signs.</summary>
    [Test]
    [Arguments("directed-global")]
    [Arguments("directed-clipped")]
    [Arguments("directed-reverse")]
    public async Task Should_match_the_directed_seed_and_global_extremum(string scenario)
    {
        var native = (await Reference())[scenario];
        var surface = MakeSurface(2, 2, (i, j) =>
        {
            var (x, y) = (i - 1d, j - 1d);
            return new(x, y, 2 - SquareControl(i) - SquareControl(j) + .4 * x - .6 * y - .13);
        });
        var sign = scenario == "directed-reverse" ? -1 : 1;
        var direction = new Vector3d(.25 * sign, -.4 * sign, sign);
        var domain = scenario == "directed-clipped" ? new Bounds2d(.1, .1, .55, .85) : Unit;

        var seed = surface.ReadDirectionalControlNetSeed(direction, domain);
        var options = new SurfaceDirectionalSearchOptions(SingleResult: true);
        var actual = surface.FindDirectionalMaxima(direction, options, domain).Single();
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(seed.OffsetFrom(new(native[7], native[8])).Length).IsLessThan(1e-12);
        await Assert.That(actual.Parameters.Min.OffsetFrom(new(native[1], native[2])).Length).IsLessThan(1e-8);
        await Assert.That(actual.Point.OffsetFrom(new(native[3], native[4], native[5])).Length).IsLessThan(1e-8);
        await Assert.That(actual.SignedCoordinate).IsEqualTo(native[6]).Within(1e-8);
        await Assert.That(surface.FindDirectionalMaxima(direction, options with
        {
            MinimumSignedCoordinate = actual.SignedCoordinate + .01,
        }, domain)).IsEmpty();
    }

    /// <summary>Chooses the side whose neighboring control has the greater signed coordinate.</summary>
    [Test]
    public async Task Should_choose_the_directed_seam_side_on_a_control_net_tie()
    {
        var native = (await Reference())["directed-seam"];
        var ring = MakeSurface(3, 1, (i, j) => i switch
        {
            1 => new(0, 1, j),
            2 => new(-1, 0, j),
            _ => new(1, 0, j),
        });
        var seed = ring.ReadDirectionalControlNetSeed(new(0, -1, 0), Unit);
        await Assert.That(seed).IsEqualTo(new Point2d(native[0], native[1]));
    }

    /// <summary>Uses the actual farthest control and retains the verified interior maximum of the bowl.</summary>
    [Test]
    public async Task Should_keep_the_interior_farthest_point()
    {
        var native = await Reference();
        var surface = MakeSurface(2, 2, (i, j) => new(i - 1, j - 1, SquareControl(i) + SquareControl(j)));
        var target = new Point3d(0, 0, 3);
        var seed = surface.ReadFarthestControlNetSeed(target, Unit);
        var leg = native["maximum-leg"];
        var witness = native["maximum-bowl-center"];
        var result = surface.SolvePoint(target, new(SurfacePointQuery.Farthest, SingleResult: true)).Single();
        await Assert.That(seed).IsEqualTo(new Point2d(leg[0], leg[1]));
        // With s = x² + y² in [0, 2], the squared objective is s + (s - 3)² and is maximal at s = 0.
        await Assert.That(result.Parameters.Min.OffsetFrom(new(.5, .5)).Length).IsLessThan(1e-8);
        await Assert.That(result.Point.OffsetFrom(new(witness[0], witness[1], witness[2])).Length).IsLessThan(1e-8);
        await Assert.That(result.Distance).IsEqualTo(witness[3]).Within(1e-8);
        await Assert.That(result.Distance).IsGreaterThan(native["maximum-global"][6]);
    }

    /// <summary>Matches the native surface evaluation at the analytically farthest affine corner.</summary>
    [Test]
    public async Task Should_select_the_farthest_affine_corner()
    {
        var reference = await Reference();
        var native = reference["maximum-plane"];
        var corner = reference["maximum-plane-corner"];
        var surface = MakeSurface(1, 1, (i, j) => new(i, j, 0));
        var result = surface.SolvePoint(new(1.5, 1.4, 2), new(SurfacePointQuery.Farthest, SingleResult: true)).Single();
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(result.Parameters.Min).IsEqualTo(default(Point2d));
        await Assert.That(result.Point.OffsetFrom(new(corner[0], corner[1], corner[2])).Length).IsLessThan(1e-12);
        await Assert.That(result.Distance).IsEqualTo(corner[3]).Within(1e-12);
        await Assert.That(result.Distance).IsGreaterThan(native[6]);
    }

    /// <summary>Checks clipped, singular, short, and long tangent strides against the original mode objective.</summary>
    [Test]
    [Arguments("stride-plane")]
    [Arguments("stride-clipped")]
    [Arguments("stride-singular")]
    [Arguments("stride-short")]
    [Arguments("stride-long")]
    [Arguments("stride-maximum")]
    [Arguments("stride-normal")]
    public async Task Should_match_the_tangent_plane_stride_and_optional_second_step(string scenario)
    {
        var native = (await Reference())[scenario];
        var (surface, target, seed, bounds, mode) = MakeStrideCase(scenario);
        var actual = surface.ReadPointSeedStride(target, seed, bounds, mode);
        await Assert.That(actual.HasValue).IsEqualTo(native[0] != 0);
        if (actual is not { } next)
            return;
        await Assert.That(next.Parameters.OffsetFrom(new(native[1], native[2])).Length).IsLessThan(1e-12);
        await Assert.That(next.Score).IsEqualTo(native[3]).Within(1e-12);
        await Assert.That(bounds.Contains(next.Parameters)).IsTrue();
    }

    private static (BSplineSurface Surface, Point3d Target, Point2d Seed, Bounds2d Bounds, SurfacePointQuery Mode)
        MakeStrideCase(string scenario)
    {
        const SurfacePointQuery closest = SurfacePointQuery.Closest;
        var plane = MakeSurface(1, 1, (i, j) => new(i, j, 0));
        var parabola = MakeSurface(2, 1, (i, j) => new(i == 2 ? 1 : 0, j, 0));
        return scenario switch
        {
            "stride-plane" => (plane, new(.8, .3, 1), new(.1, .9), Unit, closest),
            "stride-clipped" => (plane, new(2, -.1, 1), new(.35, .4), new(.3, .2, .7, .6), closest),
            "stride-singular" => (MakeSurface(1, 1, (i, _) => new(2 * i, 0, 0)),
                new(.25, .75, 1), new(.4, .3), Unit, closest),
            "stride-short" => (parabola, new(.35, .41, 1), new(.55, .4), Unit, closest),
            "stride-long" => (parabola, new(.36, .5, 1), new(.25, .5), Unit, closest),
            "stride-maximum" => (parabola, new(.36, .5, 1), new(.25, .5), Unit, SurfacePointQuery.Farthest),
            "stride-normal" => (parabola, new(.36, .5, 1), new(.25, .5), Unit, SurfacePointQuery.Normal),
            _ => throw new ArgumentOutOfRangeException(nameof(scenario)),
        };
    }

    private static double SquareControl(int i) => i == 1 ? -1 : 1;
}
