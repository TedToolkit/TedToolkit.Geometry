// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the arc midpoint cases in solidcore-ops/src/sketch_arc.rs.

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SketchArcOperationsTests
{
    /// <summary>Verifies cursor-side selection, the chord tie, and sweep precedence for a semicircle.</summary>
    [Test]
    [Arguments(5d, null, Math.PI, 1d)]
    [Arguments(-5d, null, Math.PI, -1d)]
    [Arguments(5d, 1d, null, 1d)]
    [Arguments(5d, 9d, Math.PI, 1d)]
    [Arguments(0d, null, Math.PI, -1d)]
    public async Task Should_choose_the_semicircle_midpoint_from_the_cursor(double cursorY, double? radius, double? sweep,
        double expectedY)
    {
        var success = SketchArcOperations.TryGetThirdPoint(new(1, 0), new(-1, 0), new(0, cursorY), radius, sweep,
            out var thirdPoint);

        await Assert.That(success).IsTrue();
        await Assert.That(thirdPoint.X).IsEqualTo(0d).Within(1e-12);
        await Assert.That(thirdPoint.Y).IsEqualTo(expectedY).Within(1e-12);
    }

    /// <summary>Verifies the minor and major midpoints on both sides and the first-witness tie rule.</summary>
    [Test]
    [Arguments(.25, .5)]
    [Arguments(5d, 2d)]
    [Arguments(-.25, -.5)]
    [Arguments(-5d, -2d)]
    [Arguments(1.25, .5)]
    public async Task Should_choose_the_nearest_radius_midpoint(double cursorY, double expectedY)
    {
        var success = SketchArcOperations.TryGetThirdPoint(new(1, 0), new(-1, 0), new(0, cursorY), 1.25, null,
            out var thirdPoint);

        await Assert.That(success).IsTrue();
        await Assert.That(thirdPoint.X).IsEqualTo(0d).Within(1e-12);
        await Assert.That(thirdPoint.Y).IsEqualTo(expectedY).Within(1e-12);
    }

    /// <summary>Verifies that an overflowing along-chord offset preserves the cursor's side of the chord.</summary>
    [Test]
    public async Task Should_keep_the_cursor_side_when_an_along_chord_offset_overflows()
    {
        var success = SketchArcOperations.TryGetThirdPoint(new(8e307, 0), new(1.2e308, 0), new(-1e308, -1),
            null, Math.PI, out var thirdPoint);

        await Assert.That(success).IsTrue();
        await Assert.That(thirdPoint.X / 1e308).IsEqualTo(1d).Within(1e-12);
        await Assert.That(thirdPoint.Y / 1e307).IsEqualTo(-2d).Within(1e-12);
    }

    /// <summary>Verifies that the minor arc retains its sagitta for a radius much larger than the chord.</summary>
    [Test]
    public async Task Should_preserve_a_shallow_minor_arc_midpoint()
    {
        var success = SketchArcOperations.TryGetThirdPoint(new(1, 0), new(-1, 0), new(0, 1e-16), 1e16, null,
            out var thirdPoint);

        await Assert.That(success).IsTrue();
        await Assert.That(thirdPoint.X).IsEqualTo(0d);
        await Assert.That(thirdPoint.Y).IsEqualTo(5e-17).Within(1e-30);
    }

    /// <summary>Verifies the inclusive radius allowance and refusal at the adjacent smaller value.</summary>
    [Test]
    public async Task Should_apply_the_radius_allowance_at_its_boundary()
    {
        var radius = .5 * (2 - 1e-9);
        var success = SketchArcOperations.TryGetThirdPoint(new(1, 0), new(-1, 0), new(0, 5), radius, null,
            out var thirdPoint);
        var belowLimit = SketchArcOperations.TryGetThirdPoint(new(1, 0), new(-1, 0), new(0, 5), Math.BitDecrement(radius),
            null, out _);

        await Assert.That(success).IsTrue();
        await Assert.That(thirdPoint).IsEqualTo(new Coordinate2(0, radius));
        await Assert.That(belowLimit).IsFalse();
    }

    /// <summary>Verifies the pinned refusals and the strict limits of the unsigned sweep input.</summary>
    [Test]
    [Arguments(.5, null, false)]
    [Arguments(null, 0d, false)]
    [Arguments(null, null, false)]
    [Arguments(1d, null, true)]
    [Arguments(1d, -Math.PI, false)]
    [Arguments(null, 1e-9, false)]
    [Arguments(null, Math.Tau - 1e-9, false)]
    public async Task Should_refuse_an_unavailable_arc(double? radius, double? sweep, bool coincident)
    {
        var success = SketchArcOperations.TryGetThirdPoint(new(1, 0), new(coincident ? 1 : -1, 0), new(0, 5), radius,
            sweep, out var thirdPoint);

        await Assert.That(success).IsFalse();
        await Assert.That(thirdPoint).IsEqualTo(default(Coordinate2));
    }
}
