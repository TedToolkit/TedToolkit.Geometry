// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays blend/blend_setback/convexity.rs::later_scans_are_a_first_scans_bits.

namespace TedToolkit.Geometry.Tests;

internal sealed class SetbackCurvedPerformanceParityTests
{
    [Test]
    public async Task Should_keep_the_pinned_sector_slots_and_slack_bits_as_the_same_solution_buffer_moves()
    {
        const int free = 40;
        var baseline = Enumerable.Range(0, free).Select(i => i % 3 == 0 ? -.75 : 1.125).ToArray();
        var fan = Enumerable.Range(0, 17).Select(k => Math.PI * k / 16).ToArray();
        var solution = new double[free];
        double[] changes = [0, 1e-14, 1e-10, 1e-6, 1e-3, .1, 10];
        var saved = 0L;
        var built = 0L;
        foreach (var side in new[] { -1, 1 })
        foreach (var delta in new[] { -1, -1e-9, 0, 1e-9, 1, 50 })
        {
            var fixedTerms = new BernsteinTensor[3][];
            var freeTerms = new BernsteinTensor[3 * free][];
            for (var k = 0; k < 3; k++)
            {
                var sum = 0d;
                for (var f = 0; f < free; f++)
                {
                    var sign = (f + k) % 2 == 0 ? 1 : -1;
                    var factor = sign * ((f % 7 + 1) / 13d) * (k + 1);
                    sum += baseline[f] * factor;
                    freeTerms[k * free + f] = Scalar(factor);
                }
                fixedTerms[k] = Scalar(-sum + delta + k);
            }
            var patch = new SetbackSectorPatch(new(fan, 1, fixedTerms, freeTerms), side, 1e-12);
            var kept = SetbackSectorRows.Create(free, [patch]);
            foreach (var rounded in new[] { false, true })
            for (var step = 0; step < changes.Length; step++)
            {
                for (var f = 0; f < free; f++)
                    solution[f] = baseline[f] + changes[step] * ((f + step) % 2 == 0 ? 1 : -.5);
                var selected = Enumerable.Range(0, kept.SlotCount).Select(i => (i + step) % 11 == 0).ToArray();
                var fresh = SetbackSectorRows.Create(free, [patch]);
                var before = kept.Materializations;
                var later = Scan(kept, solution, 1e-13, selected, rounded);
                var first = Scan(fresh, solution, 1e-13, selected, rounded);
                await Assert.That(later.SequenceEqual(first)).IsTrue();
                await Assert.That(kept.Materializations - before).IsEqualTo(fresh.Materializations);
                built += fresh.Materializations;
                saved += fresh.SlotCount - fresh.Materializations;

                // Independently force every unselected slot through normalization.
                var exact = Scan(new ExactRows(fresh), solution, 1e-13, selected, rounded);
                await Assert.That(later.SequenceEqual(exact)).IsTrue();
            }
        }
        await Assert.That(saved).IsGreaterThan(0L);
        await Assert.That(built).IsGreaterThan(0L);

        static BernsteinTensor[] Scalar(double c) => [new(0, 2, [c, .5 * c, -.25 * c])];
    }

    [Test]
    public async Task Should_recheck_a_satisfied_fan_at_the_strict_tolerance_boundary_even_after_mask_changes()
    {
        const double tolerance = 1e-13;
        var zero = BernsteinTensor.Constant(0);
        var one = BernsteinTensor.Constant(1);
        var pieces = new SetbackSectorPieces([0, 0], 1, [[zero], [zero], [one]], [[one], [zero], [zero]]);
        var rows = SetbackSectorRows.Create(1, [new(pieces, 1, 0)]);
        double[] point = [1];
        bool[] selected = [true, true];
        await Assert.That(Scan(rows, point, tolerance, selected, false)).IsEmpty();
        point[0] = -tolerance;
        selected[0] = false;
        await Assert.That(Scan(rows, point, tolerance, selected, false)).IsEmpty();
        point[0] = Math.BitDecrement(-tolerance);
        var next = Scan(rows, point, tolerance, selected, false);
        await Assert.That(next.Single()).IsEqualTo((BitConverter.DoubleToInt64Bits(point[0]), 0));
        selected[0] = true;
        selected[1] = false;
        await Assert.That(Scan(rows, point, tolerance, selected, false).Single())
            .IsEqualTo((BitConverter.DoubleToInt64Bits(point[0]), 1));
    }

    [Test]
    public async Task Should_fall_back_to_normalized_rows_when_the_drift_or_coefficient_bounds_overflow()
    {
        BernsteinTensor[] Scalar(double value) => [BernsteinTensor.Constant(value)];
        var patch = new SetbackSectorPatch(new([0, 0], 1, [Scalar(-.5), Scalar(0), Scalar(0)],
            [Scalar(1e-100), Scalar(1e300), Scalar(0), Scalar(0), Scalar(0), Scalar(0)]), 1, 0);
        var rows = SetbackSectorRows.Create(2, [patch]);
        bool[] selected = [false, false];
        double[] solution = [1e100, 1];
        await Assert.That(Scan(rows, solution, 0, selected, true)).IsEmpty();
        foreach (var second in new[] { -1d, 0, -double.MaxValue, 1, -double.Epsilon })
        {
            solution[1] = second;
            var actual = Scan(rows, solution, 0, selected, true);
            var exact = Scan(new ExactRows(rows), solution, 0, selected, true);
            await Assert.That(actual.SequenceEqual(exact)).IsTrue();
        }
    }

    private static List<(long Bits, int Slot)> Scan(SetbackConstraintSource rows, double[] point, double tolerance,
        bool[] selected, bool rounded)
    {
        var violations = new List<(double Slack, int Slot)>();
        rows.FindViolations(point, tolerance, selected, rounded, new double[point.Length], violations);
        return violations.ConvertAll(row => (BitConverter.DoubleToInt64Bits(row.Slack), row.Slot));
    }

    private sealed class ExactRows(SetbackSectorRows source) : SetbackConstraintSource(source.SlotCount)
    {
        internal override bool TryRead(int slot, Span<double> coefficients, out double lowerBound) =>
            source.TryRead(slot, coefficients, out lowerBound);
    }
}
