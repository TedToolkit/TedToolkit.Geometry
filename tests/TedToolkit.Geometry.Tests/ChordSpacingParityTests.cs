// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Source witnesses from SolidCore cad-geom/src/chord_step.rs at 0c742e1d.

namespace TedToolkit.Geometry.Tests;

internal sealed class ChordSpacingParityTests
{
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_place_links_about_the_original_pin_on_a_translated_bend(bool orient)
    {
        static Point3d? Path(double station) => new(23 + 10 * Math.Cos(station / 10), 17, -4 + 10 * Math.Sin(station / 10));
        var normal = new Vector3d(0, -1, 0);
        var start = Path(0)!.Value;
        var pin = Path(20 * Math.Asin(.3))!.Value;
        await Assert.That(ChordSpacing.TryCreateCopies(Path, _ => null, normal, orient, 0, 6, 4,
            out var copies, out _)).IsTrue();
        await Assert.That(copies.Length).IsEqualTo(3);
        foreach (var copy in copies)
        {
            var transform = copy.GetPlacement(start, normal);
            var station = Path(copy.Station)!.Value;
            await Assert.That(transform.Transform(start).OffsetFrom(station).Length).IsLessThan(1e-10);
            var next = orient ? Path(copy.Station + 20 * Math.Asin(.3))!.Value : Transform3d.CreateTranslation(copy.Offset).Transform(pin);
            await Assert.That(transform.Transform(pin).OffsetFrom(next).Length).IsLessThan(1e-10);
            await Assert.That(transform.Transform(normal).Subtract(normal).Length).IsLessThan(1e-14);
        }
    }

    [Test]
    public async Task Should_translate_straight_copies_from_the_original_station()
    {
        await Assert.That(ChordSpacing.TryCreateCopies(Line, _ => new(1, 0, 0), Z, true, 2, 5, 4,
            out var copies, out var reason)).IsTrue();
        await Assert.That(reason).IsEqualTo(ChordStepError.None);
        await Assert.That(copies.Length).IsEqualTo(3);
        for (var i = 0; i < copies.Length; i++)
        {
            var shift = 5 * (i + 1d);
            await Assert.That(copies[i].Station).IsEqualTo(2 + shift).Within(1e-9);
            await Assert.That(copies[i].Offset.X).IsEqualTo(shift).Within(1e-9);
            await Assert.That(copies[i].Offset.Y).IsEqualTo(0d).Within(1e-12);
            await Assert.That(copies[i].Turn).IsEqualTo(0d).Within(1e-9);
        }
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_keep_the_pinned_six_unit_pitch_around_the_ten_unit_bend(bool orient)
    {
        var stepAngle = 2 * Math.Asin(.3);
        await Assert.That(ChordSpacing.TryCreateCopies(Circle, _ => throw new InvalidOperationException(),
            Z, orient, 0, 6, 4, out var copies, out _)).IsTrue();
        await Assert.That(copies.Length).IsEqualTo(3);
        for (var i = 0; i < copies.Length; i++)
        {
            var copy = copies[i];
            var expectedAngle = (i + 1) * stepAngle;
            var position = new Point3d(10 + copy.Offset.X, copy.Offset.Y, copy.Offset.Z);
            await Assert.That(copy.Station).IsEqualTo(10 * expectedAngle).Within(1e-9);
            await Assert.That(position.OffsetFrom(Circle(i * 10 * stepAngle)!.Value).Length).IsEqualTo(6d).Within(1e-9);
            await Assert.That(copy.Turn).IsEqualTo(orient ? expectedAngle : 0d).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_find_the_first_reachable_chord_between_whole_step_probes()
    {
        // Source #25915: both stations 10 and 20 are less than 10 away from the start.
        static Point3d? Path(double s) => s switch
        {
            <= 8 => new(s, 0, 0),
            <= 16 => new(8, s - 8, 0),
            <= 20 => new(24 - s, 8, 0),
            _ => new(4, 8, 0),
        };

        await Assert.That(ChordSpacing.TryGetNextStation(Path, 0, 10, out var station, out var reason, 20)).IsTrue();
        await Assert.That(reason).IsEqualTo(ChordStepError.None);
        await Assert.That(station).IsEqualTo(14d).Within(1e-9);
    }

    [Test]
    public async Task Should_use_the_last_open_tangent_and_refuse_the_first_unreachable_copy()
    {
        static Point3d? End(double s) => new(Math.Min(s, 12), 0, 0);
        static Vector3d? Tangent(double _) => new(1, 0, 0);
        await Assert.That(ChordSpacing.TryCreateCopies(End, Tangent, Z, true, 0, 5, 3,
            out var placements, out var reason, 12)).IsTrue();
        await Assert.That(placements.Length).IsEqualTo(2);
        await Assert.That(placements[^1].Station).IsEqualTo(10d).Within(1e-9);
        await Assert.That(ChordSpacing.TryCreateCopies(End, Tangent, Z, true, 0, 5, 4,
            out var refused, out reason, 12)).IsFalse();
        await Assert.That(reason).IsEqualTo(ChordStepError.PastEnd);
        await Assert.That(refused.IsEmpty).IsTrue();

        await Assert.That(ChordSpacing.TryCreateCopies(End, _ => new(0, 1, 0), Z, true, 0, 5, 3,
            out var turns, out _, 12)).IsTrue();
        await Assert.That(turns[^1].Turn).IsEqualTo(Math.PI / 2).Within(1e-12);
        await Assert.That(ChordSpacing.TryCreateCopies(End, _ => null, Z, true, 0, 5, 3,
            out _, out reason, 12)).IsFalse();
        await Assert.That(reason).IsEqualTo(ChordStepError.Invalid);
    }

    [Test]
    public async Task Should_stop_after_the_pinned_reach_budget_and_preserve_the_last_station_allowance()
    {
        var evaluations = 0;
        Point3d? Tight(double s)
        {
            evaluations++;
            return new(2 * Math.Cos(s / 2), 2 * Math.Sin(s / 2), 0);
        }
        await Assert.That(ChordSpacing.TryGetNextStation(Tight, 0, 5, out _, out var reason)).IsFalse();
        await Assert.That(reason).IsEqualTo(ChordStepError.TooTight);
        await Assert.That(evaluations).IsEqualTo(514);
        await Assert.That(ChordSpacing.TryCreateCopies(Line, _ => null, Z, false, 0, 10.0001, 2,
            out var copies, out _, 10)).IsTrue();
        await Assert.That(copies[0].Station).IsEqualTo(10.0001).Within(1e-12);
        await Assert.That(ChordSpacing.TryCreateCopies(Line, _ => null, Z, false, 0, 10.0002, 2,
            out _, out reason, 10)).IsFalse();
        await Assert.That(reason).IsEqualTo(ChordStepError.PastEnd);
    }

    [Test]
    public async Task Should_refuse_bad_path_values_and_return_no_placements_for_zero_occurrences()
    {
        foreach (var step in new[] { double.NaN, double.PositiveInfinity, 0, -1 })
        {
            await Assert.That(ChordSpacing.TryCreateCopies(Line, _ => new(1, 0, 0), Z, true, 0, step, 3,
                out _, out var reason)).IsFalse();
            await Assert.That(reason).IsEqualTo(ChordStepError.Invalid);
        }
        await Assert.That(ChordSpacing.TryGetNextStation(_ => null, 0, 1, out _, out var missing)).IsFalse();
        await Assert.That(missing).IsEqualTo(ChordStepError.Invalid);
        await Assert.That(ChordSpacing.TryGetNextStation(_ => new(double.NaN, 0, 0), 0, 1, out _, out var bad)).IsFalse();
        await Assert.That(bad).IsEqualTo(ChordStepError.Invalid);
        await Assert.That(ChordSpacing.TryCreateCopies(Line, _ => new(1, 0, 0), Z, true, 0, 5, 0,
            out var none, out _)).IsTrue();
        await Assert.That(none.IsEmpty).IsTrue();
    }

    [Test]
    public async Task Should_preserve_underflow_in_squared_distances_and_ignore_a_nan_probe_limit()
    {
        await Assert.That(ChordSpacing.TryGetNextStation(Line, 0, 1e-200, out _, out var reason)).IsFalse();
        await Assert.That(reason).IsEqualTo(ChordStepError.TooTight);
        await Assert.That(ChordSpacing.TryGetNextStation(Circle, 0, 6, out var station, out _, double.NaN)).IsTrue();
        await Assert.That(station).IsEqualTo(20 * Math.Asin(.3)).Within(1e-9);
    }

    private static Point3d? Line(double station) => new(station, 0, 0);
    private static Point3d? Circle(double station) => new(10 * Math.Cos(station / 10), 10 * Math.Sin(station / 10), 0);
}
