// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class DrawingBreakDirectionParityTests
{
    private static DrawingBreakMap Rail(double start = 60, double end = 140) =>
        new(-Math.PI / 2, new(1, 0), .5, [new(start, end, 5)], 1000);

    // crates/geom/src/drawing_break_tests.rs::a_line_keeps_its_direction_unless_it_crosses_a_break_at_a_slant
    [Test]
    public async Task Should_require_a_directed_edge_with_two_retained_ends()
    {
        var map = Rail();
        await Assert.That(map.KeepsDirection(new(160, 50), new(200, 10))).IsTrue();
        await Assert.That(map.KeepsDirection(default, new(40, 30))).IsTrue();
        await Assert.That(map.KeepsDirection(new(0, 50), new(160, 50))).IsTrue();
        await Assert.That(map.KeepsDirection(new(200, 50), new(0, 50))).IsTrue();
        await Assert.That(map.KeepsDirection(new(40, 0), new(160, 50))).IsFalse();
        await Assert.That(map.KeepsDirection(default, new(100, 0))).IsFalse();
        await Assert.That(map.KeepsDirection(new(10, 10), new(10, 10))).IsFalse();
    }

    // engine/src/cmd/drawing_break_tests.rs::mitred_rail, cut_middle and the two angle fixtures.
    [Test]
    public async Task Should_distinguish_the_clear_and_oblique_cuts_in_a_placed_rail()
    {
        var clear = Rail();
        var oblique = Rail(170, 190);
        var origin = new Point2d(200, 180);
        var corner = new Point2d(280, 205);
        var tip = new Point2d(300, 185);
        await Assert.That(clear.KeepsPlacedDirection(origin, .5, new(200, 205), corner)).IsTrue();
        await Assert.That(clear.KeepsPlacedDirection(origin, .5, corner, tip)).IsTrue();
        await Assert.That(oblique.KeepsPlacedDirection(origin, .5, corner, tip)).IsFalse();
        await Assert.That(oblique.KeepsPlacedDirection(origin, .25, new(240, 192.5), new(250, 182.5))).IsFalse();
        var edge = clear.ClipLine(new(0, 50), new(160, 50));
        var mitre = clear.ClipLine(new(160, 50), new(200, 10));
        var along = edge[^1].End.OffsetFrom(edge[^1].Start);
        var down = mitre[0].End.OffsetFrom(mitre[0].Start);
        await Assert.That(along.TryGetAngleTo(down, out var acute)).IsTrue();
        await Assert.That((-along).TryGetAngleTo(down, out var obtuse)).IsTrue();
        await Assert.That(Math.Abs(acute - Math.PI / 4)).IsLessThan(1e-12);
        await Assert.That(Math.Abs(obtuse - 3 * Math.PI / 4)).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_keep_the_fixed_gap_and_inverse_at_multiple_scales()
    {
        foreach (var scale in new[] { .25, .5, 1, 2 })
        {
            var map = new DrawingBreakMap(-Math.PI / 2, new(1, 0), scale, [new(60, 140, 5)], 1000);
            await Assert.That(map.TryMapToPaper(new(200, 0), out var paper)).IsTrue();
            await Assert.That(paper.DistanceTo(new(120 * scale + 5, 0))).IsLessThan(1e-8);
            await Assert.That(map.TryMapToModel(paper, out var model)).IsTrue();
            await Assert.That(model.DistanceTo(new(200, 0))).IsLessThan(1e-8);
            await Assert.That(map.ShorteningMillimeters).IsEqualTo(80 * scale - 5);
            await Assert.That(map.TryMapToPaper(new(100, 0), out _)).IsFalse();
            await Assert.That(map.TryMapToModel(new(60 * scale + 2.5, 0), out _)).IsFalse();
        }
    }

    [Test]
    public async Task Should_clip_in_both_orders_and_keep_each_boundary_on_its_own_side()
    {
        var map = Rail();
        var a = new Point2d(0, 10);
        var b = new Point2d(200, 10);
        var pieces = map.ClipLine(a, b);
        await Assert.That(pieces.Length).IsEqualTo(2);
        await Assert.That(pieces[0]).IsEqualTo(new PlanarSegment2d(new(0, 5), new(30, 5)));
        await Assert.That(pieces[1]).IsEqualTo(new PlanarSegment2d(new(35, 5), new(65, 5)));
        var reverse = map.ClipLine(b, a);
        await Assert.That(reverse[0].Start).IsEqualTo(pieces[1].End);
        await Assert.That(reverse[1].End).IsEqualTo(pieces[0].Start);
        await Assert.That(map.ClipLine(new(100, 0), new(100, 60)).IsEmpty).IsTrue();
        await Assert.That(map.TryMapToPaper(new(Math.BitIncrement(60d), 0), out _)).IsTrue();
        await Assert.That(map.TryMapToPaper(new(Math.BitDecrement(140d), 0), out _)).IsTrue();
        await Assert.That(map.TryMapToModel(new(Math.BitDecrement(35d), 0), out var high)).IsTrue();
        await Assert.That(high.DistanceTo(new(140, 0))).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_sort_bands_and_preserve_the_axis_under_oblique_breaks()
    {
        var map = new DrawingBreakMap(-Math.PI / 2, new(1, 0), 1, [new(170, 130, 4), new(60, 30, 3)], 500);
        await Assert.That(map.TryMapToPaper(new(200, 12), out var p)).IsTrue();
        await Assert.That(p).IsEqualTo(new Point2d(137, 12));
        await Assert.That(map.TryMapToModel(p, out var q)).IsTrue();
        await Assert.That(q).IsEqualTo(new Point2d(200, 12));
        await Assert.That(map.ClipLine(default, new(200, 0)).Length).IsEqualTo(3);

        foreach (var degrees in new[] { -140, -90, -42, 30, 90, 135 })
        foreach (var scale in new[] { .25, .5, 1, 2 })
        foreach (var sign in new[] { 1, -2 })
        {
            var angle = degrees * (Math.PI / 180);
            var x = -Math.Sin(angle);
            var rotated = new DrawingBreakMap(angle, new(sign, 0), scale, [new(x * 80, x * 160, 5)], 1000);
            var pieces = rotated.ClipLine(default, new(240, 0));
            await Assert.That(pieces.Length).IsEqualTo(2);
            await Assert.That(Math.Abs(pieces[1].Start.X - pieces[0].End.X - 5)).IsLessThan(1e-8);
            await Assert.That(rotated.KeepsDirection(default, new(240, 0))).IsTrue();
            await Assert.That(rotated.TryMapToModel(pieces[1].End, out var original)).IsTrue();
            await Assert.That(original.DistanceTo(new(240, 0))).IsLessThan(1e-8);
        }
    }

    [Test]
    public async Task Should_check_both_lengths_and_the_sine_of_the_turn()
    {
        var map = Rail();
        await Assert.That(map.KeepsDirection(default, new(1e-9, 0))).IsFalse();
        await Assert.That(map.KeepsDirection(default, new(2e-9, 0))).IsFalse();
        await Assert.That(map.KeepsDirection(default, new(Math.BitIncrement(2e-9), 0))).IsTrue();
        // The original and paper slopes are y/200 and y/130 respectively.
        await Assert.That(map.KeepsDirection(default, new(200, 3.7e-7))).IsTrue();
        await Assert.That(map.KeepsDirection(default, new(200, 3.8e-7))).IsFalse();
    }

    [Test]
    public async Task Should_refuse_invalid_axes_limits_and_indistinguishable_gaps()
    {
        var map = Rail();
        await Assert.That(() => map.KeepsDirection(new(100, 0), new(double.NaN, 0))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => map.KeepsPlacedDirection(default, 0, default, default)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => map.ClipLine(default, default)).Throws<ArgumentException>();
        await Assert.That(() => map.TryMapToModel(new(1001, 0), out _)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new DrawingBreakMap(0, new(1, 0), 1, [], 500)).Throws<ArgumentException>();
        await Assert.That(() => new DrawingBreakMap(0, new(0, 1e-9), 1, [], 500)).Throws<ArgumentException>();
        await Assert.That(() => new DrawingBreakMap(0, new(0, 1), 1, [new(1, 2, 1)], 500)).Throws<ArgumentException>();
        await Assert.That(() => new DrawingBreakMap(0, new(0, 1), 1, [new(1, 3, 1), new(3, 5, 1)], 500)).Throws<ArgumentException>();
        await Assert.That(() => new DrawingBreakMap(0, new(0, 1), 1, [new(1, 3, .01)], 1e13)).Throws<ArgumentException>();
        var bands = Enumerable.Range(0, 65).Select(i => new DrawingBreakBand(i * 4, i * 4 + 3, 1)).ToArray();
        await Assert.That(() => new DrawingBreakMap(0, new(0, 1), 1, bands, 500)).Throws<ArgumentOutOfRangeException>();
        var maximum = new DrawingBreakMap(0, new(0, 1), 1, bands.AsSpan(0, 64), 500);
        await Assert.That(maximum.ClipLine(default, new(0, 300)).Length).IsEqualTo(64);
    }
}
