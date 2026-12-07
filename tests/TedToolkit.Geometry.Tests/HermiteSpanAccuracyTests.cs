// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class HermiteSpanAccuracyTests
{
    [Test]
    [Arguments("all-samples", 1d, 1d, .1, true)]
    [Arguments("second-fails", 1d, 1d, .05, true)]
    [Arguments("first-fails", 1d, 1d, .01, true)]
    [Arguments("dropped", 1d, 1d, .1, false)]
    [Arguments("minimum-width", 1e12, .0005, 1e-6, true)]
    public async Task Should_match_the_pinned_hermite_sampling_decision_and_prefix(string key, double height,
        double end, double tolerance, bool matchParameterization)
    {
        var reference = await SolidCoreReference.ReadObservations("hermite_span_accuracy", "TEDTOOLKIT_HERMITE_SPAN_ACCURACY_REFERENCE");
        var native = reference[key];
        var curve = CreateQuartic(height);

        var check = curve.CheckHermiteSpan(new(0, end), tolerance, matchParameterization);

        await Assert.That(check.Passes).IsEqualTo(native[0] == 1);
        await Assert.That(check.MaximumSampledDeviation).IsEqualTo(native[1]).Within(1e-9);
        if (key == "minimum-width")
            await Assert.That(check.MaximumSampledDeviation).IsGreaterThan(tolerance);
    }

    [Test]
    [Arguments("natural-fit", 1d)]
    [Arguments("clipped-fit", .001)]
    public async Task Should_match_the_pinned_refinement_limit_for_the_requested_fit_domain(string key, double fitEnd)
    {
        var native = (await SolidCoreReference.ReadObservations("hermite_fit", "TEDTOOLKIT_HERMITE_FIT_REFERENCE"))[key];
        var curve = CreateQuartic(1e12);

        var check = curve.CheckHermiteSpan(new(0, .0005), new(0, fitEnd), 1e-6, matchParameterization: true);

        await Assert.That(check.Passes).IsEqualTo(native[0] == 1);
        await Assert.That(check.MaximumSampledDeviation).IsEqualTo(native[1]).Within(1e-12);
    }

    [Test]
    public async Task Should_refine_a_short_requested_fit_until_its_model_space_error_is_within_tolerance()
    {
        const double end = .0005;
        const double tolerance = 1e-6;
        var curve = CreateQuartic(1e12);

        var fit = curve.ApproximateAsSpline(tolerance, [0, end], new(MatchParameterization: true,
            RecognizeCircularArcs: false, SplineRetention: SplineApproximationRetention.AlwaysFit));

        await Assert.That(fit.Curve.DomainStart).IsEqualTo(0);
        await Assert.That(fit.Curve.DomainEnd).IsEqualTo(end);
        await Assert.That(fit.MaximumSampledDeviation).IsLessThanOrEqualTo(tolerance);
        for (var i = 0; i <= 64; i++)
        {
            var parameter = end * i / 64;
            await Assert.That(fit.Curve.Evaluate(parameter).OffsetFrom(curve.Evaluate(parameter)).Length).IsLessThanOrEqualTo(tolerance);
        }
    }

    [Test]
    public async Task Should_reject_a_fit_domain_that_does_not_contain_the_checked_span()
    {
        var curve = CreateQuartic(1);
        await Assert.That(() => curve.CheckHermiteSpan(new(0, .5), new(.1, .9), .01)).Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineCurve CreateQuartic(double height) =>
        new(4, [default, new(.25, 0, 0), new(.5, 0, 0), new(.75, 0, 0), new(1, height, 0)],
            [0, 0, 0, 0, 0, 1, 1, 1, 1, 1]);
}
