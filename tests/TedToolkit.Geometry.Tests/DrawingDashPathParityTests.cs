// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports cad-geom/src/path.rs::dash_phase_* and engine/src/drawing_view_lines.rs hidden-edge witnesses.

namespace TedToolkit.Geometry.Tests;

internal sealed class DrawingDashPathParityTests
{
    private const double Tolerance = 1e-9;
    private static readonly double[] Pattern = [3, .75];

    [Test]
    public async Task Should_advance_by_ordered_path_lengths_and_start_independent_runs()
    {
        var path = new DrawingDashPath();
        Point2d a = default;
        var b = new Point2d(4, 0);
        var c = new Point2d(5, 0);
        await Check(path, a, b, [1, 3], 0);
        await Check(path, b, c, [1], .25);
        await Check(path, b, c, [1], 0);
        path.Reset();
        await Assert.That(path.End.HasValue).IsFalse();
        await Check(path, c, a, [5], 0);
        await Check(path, a, a, [2], 0, closed: true);
        await Assert.That(path.End.HasValue).IsFalse();
        await Check(path, a, b, [4], 0, sameCell: true);
    }

    [Test]
    [Arguments(200)]
    [Arguments(80)]
    public async Task Should_keep_a_real_gap_on_a_fragmented_twenty_millimetre_edge(int count)
    {
        var path = new DrawingDashPath();
        var step = 20d / count;
        for (var i = 0; i < count; i++)
        {
            var a = new Point2d(2 + i * step, 5);
            var b = new Point2d(2 + (i + 1) * step, 5);
            await Check(path, a, b, [a.DistanceTo(b)], i * step % 3.75);
        }
    }

    [Test]
    [Arguments(1.0000000005, false, 1)]
    [Arguments(1.0000005, true, 1)]
    [Arguments(1.0000005, false, 0)]
    public async Task Should_apply_the_supplied_grid_decision_and_keep_the_authored_endpoint(double next, bool sameCell, int phase)
    {
        var path = new DrawingDashPath();
        await Check(path, default, new(1, 0), [1], 0);
        var end = new Point2d(2, 0);
        await Check(path, new(next, 0), end, [1], phase, sameCell: sameCell);
        await Assert.That(path.End.GetValueOrDefault()).IsEqualTo(end);
    }

    [Test]
    public async Task Should_carry_the_measured_tee_seam_and_respect_cell_and_visibility_changes()
    {
        var from = new Point2d(203, 147.99996820303792);
        var end = new Point2d(203, 149.19087868710398);
        var seam = new Point2d(203, 149.19087906243251);
        var neighbor = new Point2d(203, 149.1908796);
        var path = new DrawingDashPath();
        var length = end.Y - from.Y;
        await Check(path, from, end, [length], 0);
        await Check(path, seam, new(203, 150), [1], length, sameCell: true);
        await Check(path, from, end, [length], 0);
        await Check(path, neighbor, new(203, 150), [1], 0);

        // A visible excursion returns to the same point. The next hidden run starts over.
        path.Reset();
        await Check(path, new(203, 150), end, [1], 0);
        // These ends fall in different print cells, within EPS of each other.
        await Check(path, new(3, 4), new(3, 5.00000049975), [1], 0);
        await Check(path, new(3, 5.00000050025), new(3, 6), [1], 1);
    }

    [Test]
    public async Task Should_use_the_curve_length_even_for_a_short_chord_and_retain_the_unreduced_start_phase()
    {
        var path = new DrawingDashPath();
        await Check(path, default, new(1, 0), [0, 1, 2.5], 0);
        await Assert.That(path.TryAdvance(new(1, 0), new(2, 0), false, [0], [0, 2], 0, false, out var phase)).IsTrue();
        await Assert.That(phase).IsEqualTo(3.5);
        await Assert.That(path.TryAdvance(new(2, 0), default, false, [], [0, 2], 0, false, out phase)).IsTrue();
        await Assert.That(phase).IsEqualTo(1.5);
    }

    [Test]
    public async Task Should_clear_the_run_after_invalid_input_or_overflow()
    {
        var path = new DrawingDashPath();
        double[][] bad = [[double.NaN], [double.PositiveInfinity], [-1], [double.MaxValue, double.MaxValue]];
        foreach (var values in bad)
        {
            await Refuse(default, new(1, 0), values, Pattern, Tolerance);
            await Refuse(default, new(1, 0), [1], values, Tolerance);
        }
        await Refuse(default, new(1, 0), [1], [0], Tolerance);
        await Refuse(default, new(1, 0), [1], [], Tolerance);
        await Refuse(new(double.NaN, 0), default, [1], Pattern, Tolerance);
        await Refuse(default, new(0, double.PositiveInfinity), [1], Pattern, Tolerance);
        await Refuse(default, default, [1], Pattern, -1);
        await Refuse(default, default, [1], Pattern, double.NaN);
        // The segment and the retained phase each fit, but their sum overflows.
        await Assert.That(path.TryAdvance(default, default, false, [1e308], [double.MaxValue], 0, false, out _)).IsTrue();
        await Assert.That(path.TryAdvance(default, default, false, [1e308], [double.MaxValue], 0, false, out _)).IsFalse();
        await Assert.That(path.End.HasValue).IsFalse();

        async Task Refuse(Point2d start, Point2d end, double[] lengths, double[] pattern, double tolerance)
        {
            await Check(path, new(-1, 0), default, [1], 0);
            var accepted = path.TryAdvance(start, end, false, lengths, pattern, tolerance, true, out var phase);
            await Assert.That(accepted).IsFalse();
            await Assert.That(phase).IsEqualTo(0d);
            await Assert.That(path.End.HasValue).IsFalse();
        }
    }

    private static async Task Check(DrawingDashPath path, Point2d start, Point2d end, double[] lengths, double expected,
        bool sameCell = false, bool closed = false)
    {
        var accepted = path.TryAdvance(start, end, closed, lengths, Pattern, Tolerance, sameCell, out var phase);
        await Assert.That(accepted).IsTrue();
        await Assert.That(Math.Abs(phase - expected)).IsLessThan(1e-10);
    }
}
