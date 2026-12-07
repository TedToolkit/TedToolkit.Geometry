// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts evaluation and stationary tangent tests in SolidCore's curve/conic.rs. See NOTICE.

namespace TedToolkit.Geometry.Tests.RationalConic2dTests;

internal sealed class EvaluateTests
{
    /// <summary>Checks the placed point and derivatives in each rational chart, including the ellipse join.</summary>
    [Test]
    [Arguments("ellipse", RationalConicKind.Ellipse, 2, 1, -.3, -.4, Math.PI / 6, false)]
    [Arguments("hyperbola", RationalConicKind.Hyperbola, 1.5, .7, .3, -.2, .4, false)]
    [Arguments("parabola", RationalConicKind.Parabola, 1, 0, 0, 0, 0, false)]
    [Arguments("line", RationalConicKind.Line, .5, 0, 0, 0, 0, false)]
    [Arguments("flat-ellipse", RationalConicKind.Ellipse, 2, 0, 0, 0, 0, true)]
    [Arguments("flat-hyperbola", RationalConicKind.Hyperbola, 2, 0, 0, 0, 0, true)]
    [Arguments("vertical-ellipse", RationalConicKind.Ellipse, 0, 3, 0, 0, 0, true)]
    public async Task Should_match_the_native_conic_jet(string key, RationalConicKind kind, double a, double b,
        double x, double y, double rotation, bool repair)
    {
        var row = (await ReadReference())[key];
        var conic = new RationalConic2d(kind, a, b).Transform(rotation, new(x, y));
        for (var i = 0; i < row.Length; i += 7)
        {
            var jet = conic.EvaluateWithSecondDerivative(row[i], repair);
            await Assert.That(jet.Point.X).IsEqualTo(row[i + 1]).Within(2e-13);
            await Assert.That(jet.Point.Y).IsEqualTo(row[i + 2]).Within(2e-13);
            await Assert.That(jet.FirstDerivative.X).IsEqualTo(row[i + 3]).Within(repair ? 1e-25 : 1e-11);
            await Assert.That(jet.FirstDerivative.Y).IsEqualTo(row[i + 4]).Within(repair ? 1e-25 : 1e-11);
            await Assert.That(jet.SecondDerivative.X).IsEqualTo(row[i + 5]).Within(1e-10);
            await Assert.That(jet.SecondDerivative.Y).IsEqualTo(row[i + 6]).Within(1e-10);
            await Assert.That(conic.Evaluate(row[i])).IsEqualTo(jet.Point);
            if (!repair)
                await Assert.That(conic.EvaluateWithDerivative(row[i]).Derivative).IsEqualTo(jet.FirstDerivative);
        }
    }

    /// <summary>Checks that the exact tangent remains zero unless repair is requested and poles fail explicitly.</summary>
    [Test]
    public async Task Should_expose_exact_stationary_tangents_and_refuse_asymptotic_poles()
    {
        ICurve2d conic = new RationalConic2d(RationalConicKind.Ellipse, 2, 0);
        await Assert.That(conic.EvaluateWithDerivative(0).Derivative).IsEqualTo(default(Vector2d));
        var hyperbola = new RationalConic2d(RationalConicKind.Hyperbola, 2, 1);
        await Assert.That(() => hyperbola.Evaluate(1)).Throws<ArithmeticException>();
        await Assert.That(() => hyperbola.Evaluate(-1)).Throws<ArithmeticException>();
        var large = hyperbola.Evaluate(1e180);
        await Assert.That(large.X).IsEqualTo(-2);
        await Assert.That(large.Y).IsEqualTo(-2e-180).Within(1e-194);
    }

    /// <summary>Checks natural knot filtering and confirms that placement does not change the chart.</summary>
    [Test]
    public async Task Should_preserve_knot_runs_and_compare_placements()
    {
        var conic = new RationalConic2d(RationalConicKind.Ellipse, 2, 1);
        var row = (await ReadReference())["ellipse-knots"];
        var runs = conic.GetKnotRuns(new ParameterInterval(0, 5));
        await Assert.That(runs.Single().Parameter).IsEqualTo(row[0]);
        await Assert.That(runs.Single().Multiplicity).IsEqualTo((int)row[1]);
        await Assert.That(conic.GetKnotRuns().SequenceEqual(new[] { (-1d, 3), (3d, 3) })).IsTrue();
        await Assert.That(conic.ApproximatelyEquals(conic.Transform(0, default))).IsTrue();
        await Assert.That(conic.ApproximatelyEquals(conic.Transform(.1, default))).IsFalse();
    }

    internal static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("rational_conic", "TEDTOOLKIT_RATIONAL_CONIC_REFERENCE");
}
