// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts regression cases in SolidCore's curve/step_edge.rs. See NOTICE.

namespace TedToolkit.Geometry.Tests.StepEdgeParametersTests;

internal sealed class RecoverTests
{
    /// <summary>Checks directed angular intervals, full turns and vertex deviations in radians.</summary>
    [Test]
    public async Task Should_recover_periodic_parameters_and_report_off_support_gaps()
    {
        var native = await Reference();
        var circle = new Circle3d(default, 2);
        var x = new Point3d(2, 0, 0);
        var y = new Point3d(0, 2, 0);
        var a = circle.Evaluate(5 * Math.PI / 3);
        var b = circle.Evaluate(Math.PI / 3);
        await Check(StepEdgeParameters.Recover(circle, x, y, true), native["arc-forward"], angular: true);
        await Check(StepEdgeParameters.Recover(circle, x, y, false), native["arc-reverse"], angular: true);
        await Check(StepEdgeParameters.Recover(circle, a, b, true), native["seam-forward"], angular: true);
        await Check(StepEdgeParameters.Recover(circle, a, b, false), native["seam-reverse"], angular: true);
        await Check(StepEdgeParameters.Recover(circle, y, true), native["circle-full"], angular: true);
        await Check(StepEdgeParameters.Recover(circle, y, false), native["circle-full-reverse"], angular: true);
        await Check(StepEdgeParameters.Recover(circle, x, x, true), native["circle-two-equal"], angular: true);
        await Check(StepEdgeParameters.Recover(circle, new(3, 0, 0), new(0, 2, 1), true), native["gaps"], angular: true);

        var ellipse = new Ellipse3d(default, 3, 1);
        await Check(StepEdgeParameters.Recover(ellipse, ellipse.Evaluate(Math.PI / 4), new(-3, 0, 0), false),
            native["ellipse"], angular: true);
    }

    /// <summary>Checks that open curves use vertex order while preserving their native parameter scales.</summary>
    [Test]
    public async Task Should_report_sense_disagreement_and_preserve_parameters_on_open_curves()
    {
        var native = await Reference();
        var line = new Line3d(default, new(2, 0, 0));
        var a = new Point3d(1, 0, 0);
        var b = new Point3d(5, 0, 0);
        await Check(StepEdgeParameters.Recover(line, a, b, true), native["line"]);
        await Check(StepEdgeParameters.Recover(line, b, a, false), native["line-reverse"]);
        await Check(StepEdgeParameters.Recover(line, a, b, false), native["line-mismatch"]);
        var parabola = new Parabola3d(default, 1);
        await Check(StepEdgeParameters.Recover(parabola, new(1, -2, 0), new(2.25, 3, 0), true), native["parabola"]);
        var hyperbola = new Hyperbola3d(default, 2, 1, new ParameterInterval(-5, 5));
        await Check(StepEdgeParameters.Recover(hyperbola, hyperbola.Evaluate(.5), hyperbola.Evaluate(-1), false), native["hyperbola"]);

        var spline = new BSplineCurve(1, [default, new(4, 0, 0)], [0, 0, 1, 1]);
        await Check(StepEdgeParameters.Recover(spline, a, new(4, 0, 0), true), native["spline"]);
        var rational = new BSplineCurve(2, [new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)],
            [2, 2, 2, 5, 5, 5], [1, Math.Sqrt(.5), 1]);
        await Check(StepEdgeParameters.Recover(rational, rational.Evaluate(2.75), rational.Evaluate(4), true), native["rational"]);
    }

    /// <summary>Checks both representations of a closed spline seam and the two full-turn directions.</summary>
    [Test]
    public async Task Should_choose_the_end_of_the_closed_spline_seam_using_the_edges_sense()
    {
        var native = await Reference();
        var spline = Square();
        var seam = default(Point3d);
        var middle = new Point3d(4, 4, 0);
        await Check(StepEdgeParameters.Recover(spline, seam, middle, true), native["closed-from-seam"]);
        await Check(StepEdgeParameters.Recover(spline, seam, middle, false), native["closed-from-seam-reverse"]);
        await Check(StepEdgeParameters.Recover(spline, middle, seam, true), native["closed-to-seam"]);
        await Check(StepEdgeParameters.Recover(spline, middle, seam, false), native["closed-to-seam-reverse"]);
        await Check(StepEdgeParameters.Recover(spline, seam, true), native["closed-full"]);
        await Check(StepEdgeParameters.Recover(spline, seam, false), native["closed-full-reverse"]);
        await Check(StepEdgeParameters.Recover(spline, new(4, 2, 0), new(2, 0, 0), false), native["closed-internal-reverse"]);
        await Assert.That(StepEdgeParameters.Recover(spline, seam, middle, false))
            .IsEqualTo(StepEdgeParameters.Recover(spline, seam, middle, false));
    }

    /// <summary>Checks that an unrepresentable spline interval is distinct from invalid edge inputs.</summary>
    [Test]
    public async Task Should_refuse_edges_that_require_a_new_seam_or_have_invalid_inputs()
    {
        var native = (await Reference())["refusals"];
        double[] statuses = [2, 2, 1, 1, 1, 1, 1];
        await Assert.That(native.SequenceEqual(statuses)).IsTrue();
        var spline = Square();
        var line = new Line3d(default, new(2, 0, 0));
        var a = new Point3d(1, 0, 0);
        var b = new Point3d(5, 0, 0);
        await Assert.That(() => StepEdgeParameters.Recover(spline, new(4, 4, 0), true)).Throws<NotSupportedException>();
        await Assert.That(() => StepEdgeParameters.Recover(spline, new(4, 2, 0), new(2, 0, 0), true)).Throws<NotSupportedException>();
        await Assert.That(() => StepEdgeParameters.Recover(line, a, true)).Throws<ArgumentException>();
        await Assert.That(() => StepEdgeParameters.Recover(line, a, a, true)).Throws<ArgumentException>();
        await Assert.That(() => StepEdgeParameters.Recover(line, a, b, true, -1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => StepEdgeParameters.Recover(line, a, b, true, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => StepEdgeParameters.Recover(line, a, new(double.NaN, 0, 0), true)).Throws<ArgumentException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("step_edge_parameters", "TEDTOOLKIT_STEP_EDGE_PARAMETERS_REFERENCE");

    private static BSplineCurve Square() =>
        new(1, [default, new(4, 0, 0), new(4, 4, 0), new(0, 4, 0), default], [0, 0, 1, 2, 3, 4, 4]);

    private static async Task Check(StepEdgeParameters actual, double[] native, bool angular = false)
    {
        const double epsilon = 4e-9;
        var unit = angular ? Math.PI / 180 : 1;
        await Assert.That(actual.Start).IsEqualTo(unit * native[0]).Within(epsilon);
        await Assert.That(actual.End).IsEqualTo(unit * native[1]).Within(epsilon);
        await Assert.That(actual.IsReversed).IsEqualTo(native[2] != 0);
        await Assert.That(actual.HasSenseMismatch).IsEqualTo(native[3] != 0);
        await Assert.That(actual.StartGap).IsEqualTo(native[4]).Within(epsilon);
        await Assert.That(actual.EndGap).IsEqualTo(native[5]).Within(epsilon);
        await Assert.That(actual.Interval.Min).IsEqualTo(unit * native[6]).Within(epsilon);
        await Assert.That(actual.Interval.Max).IsEqualTo(unit * native[7]).Within(epsilon);
    }
}
