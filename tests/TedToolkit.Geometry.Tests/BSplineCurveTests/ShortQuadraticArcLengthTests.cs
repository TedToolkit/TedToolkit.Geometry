// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the degenerate-interval chord from curve/curve/p5.rs::length_base_with_zone_tol.

namespace TedToolkit.Geometry.Tests;

internal sealed class ShortQuadraticArcLengthTests
{
    [Test]
    public async Task Should_measure_the_native_short_chord_only_when_it_meets_the_arc_length_budget()
    {
        const double tolerance = 1e-10;
        var reference = await SolidCoreReference.ReadObservations("span_speed", "TEDTOOLKIT_SPAN_SPEED_REFERENCE");
        var shortInterval = new ParameterInterval(.25, .25 + .5e-12);
        var curve = Parabola(0, 1);
        var translated = Parabola(Math.ScaleB(1, 40), 1);
        var native = reference["arc-short"][1];

        await Assert.That(curve.TryMeasureShortQuadraticChord(2, shortInterval.Min, shortInterval.Max, tolerance, out var chord)).IsTrue();
        await Assert.That(translated.TryMeasureShortQuadraticChord(2, shortInterval.Min, shortInterval.Max, tolerance, out var movedChord)).IsTrue();
        await Assert.That(curve.GetArcLength(shortInterval, tolerance)).IsEqualTo(chord);
        await Assert.That(translated.GetArcLength(shortInterval, tolerance)).IsEqualTo(movedChord);
        await Assert.That(movedChord).IsEqualTo(chord);
        await Assert.That(chord).IsEqualTo(native).Within(5e-16);
        var middle = shortInterval.Midpoint;
        var exactChord = shortInterval.Length * double.Hypot(4 * (1 - middle), 4 * middle);
        await Assert.That(chord).IsEqualTo(exactChord).Within(1e-25);

        var compressed = Parabola(0, .5e-12);
        await Assert.That(compressed.TryMeasureShortQuadraticChord(2, compressed.DomainStart, compressed.DomainEnd, tolerance, out _)).IsFalse();
        await Assert.That(compressed.GetArcLength(relativeTolerance: tolerance)).IsEqualTo(reference["arc-polynomial"][1]).Within(3e-11);
        await Assert.That(curve.TryMeasureShortQuadraticChord(2, shortInterval.Min, shortInterval.Max, 1e-18, out _)).IsFalse();
    }

    private static BSplineCurve Parabola(double shift, double end) => new(2,
        [new(shift, -shift, 0), new(shift + 2, -shift, 0), new(shift + 2, 2 - shift, 0)], [0, 0, 0, end, end, end]);
}
