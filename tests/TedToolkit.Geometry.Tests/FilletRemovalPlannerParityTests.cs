// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Exercises blend/fillet_removal/chain.rs::Band::plan on the cap and dome of a split hemisphere.

namespace TedToolkit.Geometry.Tests;

internal sealed class FilletRemovalPlannerParityTests
{
    private static readonly SphereSurface3d Dome = new(Frame3d.Identity, 5);

    [Test]
    public async Task Should_keep_the_plane_distance_fallback_within_both_incoming_rails()
    {
        var crest = Quarter();
        var near = Cap(1e-10);
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(crest, Dome, Cap(0), 0, 0)).IsTrue();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(crest, Dome, near, 1e-8, 2e-10)).IsTrue();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(crest, Dome, near, 5e-11, 1e-8)).IsFalse();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(crest, Dome, near, 1e-8, 5e-11)).IsFalse();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(crest, Dome, Cap(.001), 1e-6, 1e-6)).IsFalse();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(crest, Dome, Cap(0), -1, 1)).IsFalse();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(crest, Dome, Cap(0), 1, double.NaN)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_a_sphere_miss_even_if_the_stations_and_plane_agree()
    {
        // The cubic interpolates (-5,0), (0,5), (5,0) on the equator.
        // At one quarter its squared radius is 25 × (265/256).
        var bowed = new BSplineCurve(3, [new(-5, 0, 0), new(-5, 20d / 3, 0), new(5, 20d / 3, 0), new(5, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        foreach (var t in new[] { 0, .5, 1 })
            await Assert.That(bowed.Evaluate(t).OffsetFrom(default).Length).IsEqualTo(5d).Within(1e-13);
        await Assert.That(bowed.Evaluate(.25).OffsetFrom(default).LengthSquared).IsEqualTo(25d * 265 / 256).Within(1e-13);
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(bowed, Dome, Cap(0), 1, 1)).IsFalse();

        // implicit.rs::curve_off_bound supplies no distance fallback for spheres.
        var close = new SphereSurface3d(Frame3d.Identity, 5 + 1e-10);
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(Quarter(), close, Cap(0), 1e-8, 1e-8)).IsFalse();
    }

    [Test]
    public async Task Should_check_every_span_of_a_crest_crossing_a_rational_station()
    {
        var rim = new CircularArc3d(new Circle3d(Frame3d.Identity, 5), 0, Math.PI).ToBSplineCurve();
        await Assert.That(rim.GetBezierSpans().Length).IsGreaterThan(1);
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(rim, Dome, Cap(0), 1e-8, 1e-8)).IsTrue();
        var poles = rim.ControlPoints.ToArray();
        poles[^2] = poles[^2] with { Z = 1e-3 };
        var lifted = new BSplineCurve(rim.Degree, poles, rim.Knots, rim.Weights);
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(lifted, Dome, Cap(0), 1e-8, 1e-8)).IsFalse();
    }

    [Test]
    public async Task Should_charge_the_plane_fallback_for_both_halves_when_only_one_misses_the_cap()
    {
        // Reparameterize the first quarter circle by a positive rational map:
        // its weights scale as (s², s, 1). The small weight makes the first
        // half's distance allowance substantial even at exactly zero residual.
        var w = Math.Sqrt(.5);
        double[] weights = [1e-6, 1e-3 * w, 1, w, 1];
        var flat = Rim(0);
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(flat, Dome, Cap(0), 0, 0)).IsTrue();
        var mixed = Rim(1e-10);
        var spans = mixed.GetBezierSpans();
        await Assert.That(spans.Length).IsEqualTo(2);
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(spans[0], Dome, Cap(0), 0, 0)).IsTrue();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(spans[1], Dome, Cap(0), 1e-6, 1e-6)).IsTrue();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(mixed, Dome, Cap(0), 1e-6, 1e-6)).IsFalse();
        await Assert.That(ExactRoundBuilder.CertifyFilletRemovalCrest(mixed, Dome, Cap(0), .1, .1)).IsTrue();

        BSplineCurve Rim(double z) => new(2,
            [new(5, 0, 0), new(5, 5, 0), new(0, 5, 0), new(-5, 5, 0), new(-5, 0, z)],
            [0, 0, 0, .5, .5, 1, 1, 1], weights);
    }

    private static PlanarSurface3d Cap(double level) => new(new(0, 0, level), new(1, 0, 0), new(0, 1, 0));

    private static BSplineCurve Quarter() => new(2, [new(5, 0, 0), new(5, 5, 0), new(0, 5, 0)],
        [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
}
