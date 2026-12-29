// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the coincident RegionBoundary cases in solidcore-ssi/src/lib.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class CoincidentSplineRimTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);
    private static readonly double Link = Math.ScaleB(1d, -23);
    private static readonly double[] Line = [0, 0, 1, 1];
    private static readonly double[] Cubic = [0, 0, 0, 0, 1, 1, 1, 1];

    // cubic_wave_edge_not_omitted_as_collapsed
    [Test]
    public async Task Should_keep_both_extrema_on_each_wave_edge_despite_the_nearly_coincident_endpoints()
    {
        var width = Math.ScaleB(1d, -42);
        var controls = new[] { 0, 1d / 6, -1d / 6, 0 }.SelectMany((z, i) =>
            new[] { new Point3d(width * i / 3, 0, z), new Point3d(width * i / 3, 1, z) }).ToArray();
        var samples = await SingleRim(new(3, 1, controls, Cubic, Line));
        foreach (var v in new[] { 0d, 1d })
        {
            var heights = samples.Where(s => Math.Abs(s.First.Y - v) < 1e-9).Select(s => s.Point.Z).ToArray();
            await Assert.That(heights.Max()).IsGreaterThanOrEqualTo(.045);
            await Assert.That(heights.Min()).IsLessThanOrEqualTo(-.045);
        }
    }

    // thin_patch_2_pow_neg_25_keeps_both_long_rims
    [Test]
    public async Task Should_keep_both_long_rims_of_a_patch_narrower_than_the_link_tolerance()
    {
        var width = Math.ScaleB(1d, -25);
        var controls = new[] { 0, width }.SelectMany(x => new[]
        {
            new Point3d(x, 0, 0), new Point3d(x, .25, 0), new Point3d(x, .75, 0), new Point3d(x, 1, 1),
        }).ToArray();
        var samples = await SingleRim(new(1, 3, controls, Line, Cubic));
        foreach (var u in new[] { 0d, 1d })
            await Assert.That(samples.Any(s => Math.Abs(s.First.X - u) < 1e-12 && s.First.Y is > .2 and < .8 &&
                Math.Abs(s.Point.X - u * width) < 1e-12)).IsTrue();
    }

    // periodic_coincident_tube_cancels_seam and weighted_periodic_tube_cancels_seam.
    // For the weighted chart Rust leaves the path open in UV. The managed result exposes
    // the spatial curve and both UV curves separately, so both one-sided endpoints are observable.
    [Test]
    [Arguments(false, false)]
    [Arguments(false, true)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_cancel_the_exact_seam_and_keep_two_oriented_end_rims(bool weighted, bool swap)
    {
        var first = Tube(weighted, swap);
        var second = Tube(weighted, swap);
        var hit = SurfaceIntersections.IntersectSplines(first, Unit, second, Unit, Link);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.Junctions.Length).IsEqualTo(0);
        await Assert.That(hit.Curves.Length).IsEqualTo(2);
        var cells = hit.Overlaps.ToArray();
        await Assert.That(cells.Length).IsEqualTo(4);
        for (var i = 0; i < 4; i++)
        {
            var low = i * .25;
            var high = low + .25;
            var domain = swap ? new Bounds2d(0, low, 1, high) : new Bounds2d(low, 0, high, 1);
            await Assert.That(cells.Contains(new SplineSurfaceOverlap(domain, domain))).IsTrue();
        }

        var ends = new HashSet<int>();
        foreach (var curve in hit.Curves.ToArray())
        {
            var samples = await Sample(curve, first, second);
            var top = samples[0].Point.Z > 1;
            var level = top ? 1 : 0;
            ends.Add(level);
            await Assert.That(samples.All(s => Math.Abs(s.Point.Z - 2 * level) < 1e-12)).IsTrue();
            await Assert.That(Gap(samples[0].Point, samples[^1].Point)).IsLessThan(1e-12);

            // Traverse the boundary with the coincident region on the left in the active chart.
            var forward = top == swap;
            var start = forward ? 0d : 1d;
            foreach (var uv in new[] { samples.Select(s => s.First).ToArray(), samples.Select(s => s.Second).ToArray() })
            {
                var around = uv.Select(p => swap ? p.Y : p.X).ToArray();
                await Assert.That(around[0]).IsEqualTo(start);
                await Assert.That(around[^1]).IsEqualTo(1 - start);
                await Assert.That(uv.All(p => (swap ? p.X : p.Y) == level)).IsTrue();
                await Assert.That(around.Zip(around.Skip(1), (a, b) => forward ? b > a : b < a).All(ok => ok)).IsTrue();
                foreach (var knot in new[] { .25, .5, .75 })
                    await Assert.That(around.Any(x => Math.Abs(x - knot) < 1e-12)).IsTrue();
            }
        }
        await Assert.That(ends.Count).IsEqualTo(2);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_retain_both_vertical_edges_of_an_open_seam_below_link_tolerance(bool swap)
    {
        var first = Tube(false, swap, Math.ScaleB(1d, -49));
        var second = Tube(false, swap, Math.ScaleB(1d, -49));
        var hit = SurfaceIntersections.IntersectSplines(first, Unit, second, Unit, Link);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(4);
        var samples = new List<RimSample>();
        foreach (var curve in hit.Curves.ToArray())
            samples.AddRange(await Sample(curve, first, second));
        foreach (var side in new[] { 0d, 1d })
        {
            var edge = samples.Where(s => OnSide(s.First) && OnSide(s.Second)).ToArray();
            await Assert.That(edge.Any(s => s.Point.Z is > .25 and < .75)).IsTrue();
            await Assert.That(edge.Any(s => s.Point.Z is > 1.25 and < 1.75)).IsTrue();

            bool OnSide(Point2d uv) => Math.Abs((swap ? uv.Y : uv.X) - side) < 1e-12;
        }
    }

    // Managed precision controls. No representable parameter lies inside the first span,
    // so an interpolated spatial midpoint there could be about sqrt(.5) from either lift.
    [Test]
    public async Task Should_keep_the_seam_and_valid_lifts_when_the_first_span_is_one_ulp_wide()
    {
        var surface = new BSplineSurface(1, 1, Tube(false, false).ControlPoints,
            [1, 1, Math.BitIncrement(1d), 1.5, 1.75, 2, 2], Line, [1, 1, 1, 1, 1, 1, 1, 1, 1, 1]);
        var domain = new Bounds2d(1, 0, 2, 1);
        var hit = SurfaceIntersections.IntersectSplines(surface, domain, surface, domain, 1e-7);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(4);
        var hasSeam = false;
        foreach (var curve in hit.Curves.ToArray())
        {
            var samples = await Sample(curve, surface, surface, domain);
            hasSeam |= samples.Any(s => s.Point.Z is > .5 and < 1.5 &&
                Math.Abs(s.Point.X - 1) < 1e-12 && Math.Abs(s.Point.Y) < 1e-12);
        }
        await Assert.That(hasSeam).IsTrue();
    }

    [Test]
    public async Task Should_preserve_the_singular_cell_refusal_for_an_extreme_weight_ratio()
    {
        var w = Math.ScaleB(1d, -54);
        var surface = new BSplineSurface(1, 1, Tube(false, false).ControlPoints,
            [0, 0, .25, .5, .75, 1, 1], Line, [1, 1, 1, 1, 1, 1, 1, 1, w, w]);
        await Assert.That(() => SurfaceIntersections.IntersectSplines(surface, Unit, surface, Unit, 1e-7))
            .Throws<ArithmeticException>();
    }

    private static BSplineSurface Tube(bool weighted, bool swap, double gap = 0)
    {
        Point2d[] ring = [new(1, 0), new(0, 1), new(-1, 0), new(0, -1), new(1, -gap)];
        var controls = ring.SelectMany(p => new[] { new Point3d(p.X, p.Y, 0), new Point3d(p.X, p.Y, 2) }).ToArray();
        double[] weights = weighted ? [1, 1, 1, 1, 1, 1, 1, 1, 2, 2] : [];
        var tube = new BSplineSurface(1, 1, controls, [0, 0, .25, .5, .75, 1, 1], Line, weights);
        return swap ? tube.SwapUV() : tube;
    }

    private static async Task<RimSample[]> SingleRim(BSplineSurface surface)
    {
        var hit = SurfaceIntersections.IntersectSplines(surface, Unit, surface, Unit, Link);
        await Assert.That(hit.Overlaps.Length).IsEqualTo(1);
        await Assert.That(hit.Points.Length).IsEqualTo(0);
        var samples = await Sample(hit.Curves.ToArray().Single(), surface, surface);
        await Assert.That(Gap(samples[0].Point, samples[^1].Point)).IsLessThan(1e-12);
        return samples;
    }

    private readonly record struct RimSample(Point3d Point, Point2d First, Point2d Second);

    private static async Task<RimSample[]> Sample(SplineSurfaceIntersectionCurve curve, BSplineSurface first,
        BSplineSurface second, Bounds2d? range = null)
    {
        var domain = range ?? Unit;
        await Assert.That(curve.Kind).IsEqualTo(SplineSectionKind.CoincidentBoundary);
        var knots = curve.Curve.Knots.ToArray().Concat(curve.FirstParameters.Knots.ToArray())
            .Concat(curve.SecondParameters.Knots.ToArray()).Distinct().Order().ToArray();
        var samples = new List<RimSample>();
        var worst = 0d;
        for (var i = 1; i < knots.Length; i++)
        for (var j = i == 1 ? 0 : 1; j <= 16; j++)
        {
            var t = j == 16 ? knots[i] : knots[i - 1] + (knots[i] - knots[i - 1]) * (j / 16d);
            var p = curve.Curve.Evaluate(t);
            samples.Add(new(p, Check(first, curve.FirstParameters), Check(second, curve.SecondParameters)));

            Point2d Check(BSplineSurface surface, BSplineCurve trace)
            {
                var raw = trace.Evaluate(t);
                var uv = new Point2d(raw.X, raw.Y);
                if (!domain.Contains(uv, 1e-12))
                    throw new InvalidOperationException($"UV {uv} outside {domain} at {t:R}.");
                var lift = surface.Evaluate(Math.Clamp(uv.X, domain.Min.X, domain.Max.X),
                    Math.Clamp(uv.Y, domain.Min.Y, domain.Max.Y));
                worst = Math.Max(worst, Gap(p, lift));
                return uv;
            }
        }
        await Assert.That(worst).IsLessThan(1e-12);
        return [.. samples];
    }

    private static double Gap(Point3d a, Point3d b) =>
        double.Hypot(double.Hypot(a.X - b.X, a.Y - b.Y), a.Z - b.Z);
}
