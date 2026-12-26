// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the wave and clipped spline cases in heal/stitch/bounds.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class StitchCorrespondenceReuseTests
{
    /// <summary>The 400 and 401 pole splines share the active stations but have different end knots.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_certify_the_corresponding_displacement_instead_of_the_motion_of_each_edge(bool reverse)
    {
        const double gap = 1e-8;
        var first = Profile(400, 0);
        var second = Profile(401, gap);
        var clip = new ParameterInterval(3, 390);
        var other = clip;
        if (reverse)
        {
            other = new(second.DomainEnd - clip.Max, second.DomainEnd - clip.Min);
            second = second.Reverse();
        }

        // Independent position boxes lose at least the X travel of one cell, 387/64.
        var proved = first.TryBoundCorrespondenceGap(clip, second, other, out var bound, reverse);
        await Assert.That(proved).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(gap);
        await Assert.That(bound).IsLessThan(1e-7);
    }

    /// <summary>Replays the two long cubic waves and checks the whole-interval result against their equal active portions.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_cover_the_native_clipped_wave_with_and_without_positive_rational_weights(bool rational)
    {
        var first = Profile(400, 0, wave: true, rational: rational);
        var second = Profile(401, 0, wave: true, rational: rational);
        var interval = new ParameterInterval(3, 390);
        var proved = first.TryBoundCorrespondenceGap(interval, second, interval, out var bound);
        await Assert.That(proved && double.IsFinite(bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(0);
        foreach (var t in new[] { 3d, 41.375, 203, 387.125, 390 })
            await Assert.That(first.Evaluate(t)).IsEqualTo(second.Evaluate(t));
    }

    /// <summary>The derivative on either side of the full knot is zero in Y. The gap still reaches three at the cut.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_both_limits_of_a_cut_at_a_jump(bool reverse)
    {
        var step = BSplineCurve.FromControlNet(1,
            [default, new(.25, 0, 0), new(.5, 0, 0), new(.5, 3, 0), new(1, 3, 0)], [0, 0, .25, .5, .5, 1, 1]);
        var side = new LineSegment3d(default, new(.5, 0, 0));
        var line = reverse ? new LineSegment3d(side.End, side.Start) : side;
        var clip = new ParameterInterval(0, .5);
        await Assert.That(step.TryBoundCorrespondenceGap(clip, line, new(0, 1), out var bound, reverse)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(3);
        await Assert.That(bound).IsLessThan(3.01);
        await Assert.That(step.TryBoundCorrespondenceGap(new(.5), line, new(1), out var limits)).IsTrue();
        await Assert.That(limits).IsGreaterThanOrEqualTo(3);
    }

    /// <summary>Exercises the local chart on an unclamped fit and a line, including refusal and cancellation.</summary>
    [Test]
    public async Task Should_use_only_the_valid_part_of_the_unclamped_chart()
    {
        var curve = BSplineCurve.CreateUnclamped(2, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0), new(4, 0, 0)],
            [0, 1, 2, 3, 4, 5, 6, 7]);
        var line = new LineSegment3d(new(.75, 0, 0), new(3.25, 0, 0));
        var active = new ParameterInterval(2.25, 4.75);
        var unit = new ParameterInterval(0, 1);
        await Assert.That(curve.TryBoundCorrespondenceGap(active, line, unit, out var gap)).IsTrue();
        await Assert.That(gap).IsLessThan(1e-7);
        await Assert.That(curve.TryBoundCorrespondenceGap(new(1.99, 4.75), line, unit, out _)).IsFalse();
        await Assert.That(() => curve.TryBoundCorrespondenceGap(active, line, unit, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineCurve Profile(int count, double shift, bool wave = false, bool rational = false)
    {
        var points = new Point3d[count];
        for (var i = 0; i < count; i++)
            points[i] = new(i, wave ? (7 * i % 11) / 3d + .01 * i * i : 0, shift);
        var end = count - 3;
        double[] knots = [0, 0, 0, 0, .. Enumerable.Range(1, end - 1).Select(i => (double)i), end, end, end, end];
        double[] weights = rational ? [.. Enumerable.Range(0, count).Select(i => 1d + .25 * (i % 3))] : [];
        return new(3, points, knots, weights);
    }
}
