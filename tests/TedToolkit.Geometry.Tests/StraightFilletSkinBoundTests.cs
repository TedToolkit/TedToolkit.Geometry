// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays skin_bound.rs::bulged_tube and its solved constant-radius ball families.

namespace TedToolkit.Geometry.Tests;

internal sealed class StraightFilletSkinBoundTests
{
    private static readonly LineSegment3d Span = new(default, new(1, 0, 0));

    [Test]
    [Arguments(0d)]
    [Arguments(3e-5)]
    [Arguments(-3e-5)]
    [Arguments(1e-3)]
    [Arguments(-1e-3)]
    public async Task Should_bound_both_sides_of_the_native_quarter_tube(double offset)
    {
        var skin = Tube(2 + offset, 0);
        await Assert.That(skin.TryBoundStraightFilletSkin(Span, 2, 4e-5, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(Math.Abs(offset));
        await Assert.That(bound).IsLessThan(Math.Abs(offset) * (1 + 1e-6) + 1e-12);
    }

    [Test]
    [Arguments(1e-4)]
    [Arguments(-1e-4)]
    [Arguments(2e-3)]
    [Arguments(.1)]
    public async Task Should_cover_the_unsampled_bulge_between_three_exact_ball_sections(double bump)
    {
        var skin = Tube(2, bump);
        foreach (var u in new[] { 0d, .5, 1 })
        {
            var p = skin.Evaluate(u, .375);
            await Assert.That(Math.Sqrt(p.Y * p.Y + p.Z * p.Z)).IsEqualTo(2d).Within(1e-14);
        }
        var neighbors = new LineSegment3d(new(-.25, 0, 0), new(1.25, 0, 0));
        await Assert.That(skin.TryBoundStraightFilletSkin(neighbors, 2, 4e-5, out var bound)).IsTrue();
        var peak = Math.Abs(bump) / (12 * Math.Sqrt(3));
        await Assert.That(bound).IsGreaterThanOrEqualTo(peak);
        await Assert.That(bound).IsLessThanOrEqualTo(Math.Max(1.5 * peak, 4e-5));
    }

    [Test]
    public async Task Should_bound_the_end_balls_only_where_the_skin_extends_beyond_the_center_segment()
    {
        var skin = Tube(2, 0);
        var shortSpine = new LineSegment3d(new(.75, 0, 0), new(.25, 0, 0));
        await Assert.That(skin.TryBoundStraightFilletSkin(shortSpine, 2, 1e-5, out var full)).IsTrue();
        var exact = Math.Sqrt(4 + .25 * .25) - 2;
        await Assert.That(full).IsGreaterThanOrEqualTo(exact);
        await Assert.That(full).IsLessThan(exact + 1e-10);
        await Assert.That(skin.TryBoundStraightFilletSkin(shortSpine, 2, 1e-5, out var middle, new(.3, .1, .7, .9))).IsTrue();
        await Assert.That(middle).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_leave_the_bound_unproved_for_an_invalid_spine_or_uv_rectangle()
    {
        var skin = Tube(2, 0);
        await Assert.That(skin.TryBoundStraightFilletSkin(default, 2, 1e-5, out var degenerate)).IsFalse();
        await Assert.That(double.IsPositiveInfinity(degenerate)).IsTrue();
        await Assert.That(skin.TryBoundStraightFilletSkin(Span, 2, 1e-5, out var outside, new(-1, 0, .5, 1))).IsFalse();
        await Assert.That(double.IsPositiveInfinity(outside)).IsTrue();
        await Assert.That(() => skin.TryBoundStraightFilletSkin(Span, 2, 1e-5, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface Tube(double radius, double bump)
    {
        double[] radii = [radius, radius + bump / 6, radius - bump / 6, radius];
        var grid = new List<Point3d>();
        var weights = new List<double>();
        for (var i = 0; i < radii.Length; i++)
        {
            var x = i / 3d;
            var r = radii[i];
            grid.AddRange([new(x, 0, r), new(x, r, r), new(x, r, 0)]);
            weights.AddRange([1, 1 / Math.Sqrt(2), 1]);
        }
        return new(3, 2, [.. grid], [0, 0, 0, 0, 1, 1, 1, 1], [0, 0, 0, 1, 1, 1], [.. weights]);
    }
}
