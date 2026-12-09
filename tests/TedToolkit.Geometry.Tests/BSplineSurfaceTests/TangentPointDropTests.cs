namespace TedToolkit.Geometry.Tests;

internal sealed class TangentPointDropTests
{
    private static readonly Point3d[] NativePoints = [new(1, 1, 1), default];
    private static readonly double[] QuadraticKnots = [0, 0, 0, 1, 1, 1];

    [Test]
    public async Task Should_match_native_absolute_uv_points_without_clamping()
    {
        var sentinel = new Point2d(12, 34);
        var uv = new[] { sentinel, sentinel, sentinel };

        // surface.surface_p7, drop_pts_bump_0.5_0.5.
        await Assert.That(NativeBump().TryDropPointsToTangentPlane(.5, .5, NativePoints, uv)).IsTrue();
        await Match(uv[0], new(.23254547750255572, .20024037291967062));
        await Match(uv[1], new(-.24918582365949415, -.2476789332915218));
        await Assert.That(uv[2]).IsEqualTo(sentinel);

        // surface.surface_p7, drop_pts_pole_0.5_0.5. The anchor is in the regular interior.
        await Assert.That(NativePole().TryDropPointsToTangentPlane(.5, .5, NativePoints, uv)).IsTrue();
        await Match(uv[0], new(.4, 1));
        await Match(uv[1], new(.2, .5));
    }

    [Test]
    public async Task Should_use_the_requested_knot_side_and_anchor_the_affine_projection()
    {
        var surface = new BSplineSurface(1, 1,
            [new(0, 0, 0), new(0, 1, 0), new(.5, 0, 0), new(.5, 1, 0), new(1.5, 0, 0), new(1.5, 1, 0)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        Point3d[] points = [new(1, .7, 7), new(.5, .4, -11)];
        var uv = new Point2d[points.Length];

        await Assert.That(surface.TryDropPointsToTangentPlane(.5, .4, points, uv, SplineKnotSide.Left)).IsTrue();
        await Match(uv[0], new(1, .7));
        await Match(uv[1], new(.5, .4));
        await Assert.That(surface.TryDropPointsToTangentPlane(.5, .4, points, uv, SplineKnotSide.Right)).IsTrue();
        await Match(uv[0], new(.75, .7));
        await Match(uv[1], new(.5, .4));
    }

    [Test]
    [Arguments(false, false, false)]
    [Arguments(false, true, false)]
    [Arguments(true, false, false)]
    [Arguments(true, true, false)]
    [Arguments(false, false, true)]
    public async Task Should_use_the_native_mixed_partial_at_the_collapsed_boundary(bool upper, bool swapped, bool rational)
    {
        // surface.surface_p7, drop_pts_pole_0_0. A doubled middle row weight doubles the live boundary partial.
        var surface = NativePole(rational);
        if (upper)
            surface = surface.ReverseU();
        if (swapped)
            surface = surface.SwapUV();
        var (u, v) = swapped ? (0d, upper ? 1d : 0d) : (upper ? 1d : 0d, 0d);
        var uv = new Point2d[NativePoints.Length];

        await Assert.That(surface.TryDropPointsToTangentPlane(u, v, NativePoints, uv)).IsTrue();
        await MatchPole(uv[0], .4, 81818181818.18182);
        await MatchPole(uv[1], .2, 18181818181.818184);

        async Task MatchPole(Point2d actual, double ordinary, double repaired)
        {
            if (rational)
                ordinary /= 2;
            await Assert.That(swapped ? actual.Y : actual.X).IsEqualTo(upper ? 1 - ordinary : ordinary).Within(1e-12);
            await Assert.That(swapped ? actual.X : actual.Y).IsEqualTo(repaired).Within(1e-3);
        }
    }

    [Test]
    public async Task Should_repair_an_exact_rational_boundary_despite_quotient_roundoff()
    {
        var surface = new BSplineSurface(1, 1,
            [new(.1, 0, 0), new(.1, 0, 0), new(-.9, 0, 0), new(-.9, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], [1, 3, 1, 3]);
        var uv = new Point2d[1];

        await Assert.That(surface.TryDropPointsToTangentPlane(0, 0, [new(.1, .121, 0)], uv)).IsTrue();
        await Assert.That(uv[0].X).IsEqualTo(0d).Within(1e-12);
        await Assert.That(uv[0].Y).IsEqualTo(1e10).Within(1e-4);
    }

    [Test]
    public async Task Should_keep_the_destination_when_the_basis_or_any_point_cannot_be_projected()
    {
        var folded = new BSplineSurface(2, 2,
            [new(0, 0, 0), new(1, 2, 0), new(2, 4, 0),
             new(1, 2, 0), new(2, 4, 0), new(3, 6, 0),
             new(2, 4, 0), new(3, 6, 0), new(4, 8, 0)], QuadraticKnots, QuadraticKnots);
        var sentinel = new Point2d(12, 34);
        var uv = new[] { sentinel, sentinel };

        // surface.surface_p7, drop_pts_fold_0_0, status 1001 for dependent nonzero tangents.
        await Assert.That(folded.TryDropPointsToTangentPlane(0, 0, NativePoints, uv)).IsFalse();
        await Assert.That(NativePole().TryDropPointsToTangentPlane(Math.ScaleB(1, -45), 0, NativePoints, uv)).IsFalse();
        await Assert.That(NativePole().TryDropPointsToTangentPlane(0, 0, [NativePoints[0], new(0, 50, 1)], uv)).IsFalse();
        var parallelRepair = new BSplineSurface(1, 1, [new(0, 0, 1), new(0, 0, 1), new(2, 0, 1), new(6, 0, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        await Assert.That(parallelRepair.TryDropPointsToTangentPlane(0, 0, NativePoints, uv)).IsFalse();
        await Assert.That(NativeBump().TryDropPointsToTangentPlane(.5, .5, [NativePoints[0], new(double.NaN, 0, 0)], uv)).IsFalse();
        await Assert.That(uv.All(value => value == sentinel)).IsTrue();
    }

    private static BSplineSurface NativeBump()
    {
        double[] heights =
        [
            0, .2727892280477045, -.22704074859237844, -.08382464945967776,
            .25244129544236893, .042336002417960164, -.2876772823989415, .1970959796156367,
            .2727892280477045, -.22704074859237844, -.08382464945967776, .2968074739870145,
            .042336002417960164, -.2876772823989415, .1970959796156367, .12363554557252697,
        ];
        var points = new Point3d[heights.Length];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(i / 4, i % 4, heights[i]);
        ReadOnlySpan<double> knots = [0, 0, 0, .5, 1, 1, 1];
        return new(2, 2, points, knots, knots);
    }

    private static BSplineSurface NativePole(bool rational = false) => new(2, 2,
        [new(0, 0, 1), new(0, 0, 1), new(0, 0, 1),
         new(1, -1, .5), new(1, 0, .5), new(1, 1, .5),
         new(2, -2, 0), new(2, 0, 0), new(2, 2, 0)], QuadraticKnots, QuadraticKnots,
        rational ? [1, 1, 1, 2, 2, 2, 1, 1, 1] : []);

    private static async Task Match(Point2d actual, Point2d expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected.X).Within(1e-12);
        await Assert.That(actual.Y).IsEqualTo(expected.Y).Within(1e-12);
    }
}
