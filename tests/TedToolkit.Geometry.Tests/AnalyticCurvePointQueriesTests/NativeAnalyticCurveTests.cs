// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Mirrors my_test_analytic_curves in tests/prog_test/src/smCurveTest.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.AnalyticCurvePointQueriesTests;

internal sealed class NativeAnalyticCurveTests
{
    [Test]
    public async Task Should_find_and_reverse_point_solutions_on_the_five_trimmed_analytic_curves()
    {
        var line = new Line3d(new(1, 0, 0), new(0, 0, 1));
        var lineInterval = new ParameterInterval(-1, 2);
        var lineSpline = new BSplineCurve(1, [line.Evaluate(-1), line.Evaluate(2)], [-1, -1, 2, 2]);
        var reversedLine = new Line3d(line.Evaluate(1), new(0, 0, -1));

        await Assert.That(Frame3d.TryCreate(new(1, 0, 0), new(1, 0, 0), new(0, 0, 1), out var circleFrame)).IsTrue();
        await Assert.That(Frame3d.TryCreate(new(1, 0, 0), new(1, 0, 0), new(0, 0, -1), out var reversedCircleFrame)).IsTrue();
        var circle = new CircularArc3d(new Circle3d(circleFrame, .5), 0, Math.PI / 2);
        var reversedCircle = new CircularArc3d(new Circle3d(reversedCircleFrame, .5), 3 * Math.PI / 2, Math.Tau);
        var ellipse = new EllipticalArc3d(new Ellipse3d(circleFrame, 1, .5), 0, 3 * Math.PI / 2);
        var reversedEllipse = new EllipticalArc3d(ellipse.Ellipse, 3 * Math.PI / 2, -3 * Math.PI / 2);

        await Assert.That(Frame3d.TryCreate(default, new(-1, 0, 0), new(0, 0, 1), out var conicFrame)).IsTrue();
        var parabola = new Parabola3d(conicFrame, .5).WithDomain(new(-1, 2));
        var hyperbola = new Hyperbola3d(conicFrame, 1, 1).WithDomain(new(-1, 2));

        await Check(line, lineSpline, reversedLine, lineInterval);
        await Check(circle, circle.ToBSplineCurve(), reversedCircle);
        await Check(ellipse, ellipse.ToBSplineCurve(), reversedEllipse);
        await Check(parabola, parabola.ToBSplineCurve(), parabola.Reverse());
        await Check(hyperbola, hyperbola.ToBSplineCurve(), hyperbola.Reverse());
    }

    private static async Task Check(ICurve3d curve, BSplineCurve spline, ICurve3d reverse, ParameterInterval? lineInterval = null)
    {
        const double tolerance = 1e-5;
        var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, tolerance);
        var label = curve.GetType().Name;
        var forwardStart = lineInterval?.Min ?? curve.DomainStart;
        var forwardEnd = lineInterval?.Max ?? curve.DomainEnd;
        var reverseStart = lineInterval?.Min ?? reverse.DomainStart;
        var reverseEnd = lineInterval?.Max ?? reverse.DomainEnd;
        for (var i = 0; i <= 10; i++)
        {
            var fraction = i / 10d;
            var location = spline.Evaluate(AtFraction(spline.DomainStart, spline.DomainEnd, fraction));
            var solutions = curve.SolvePoint(location, options, lineInterval);
            var reversedSolutions = reverse.SolvePoint(location, options, lineInterval);
            await Assert.That(solutions.Length > 0 && reversedSolutions.Length > 0).IsTrue().Because(label);
            foreach (var solution in solutions)
            {
                var analytic = curve.EvaluateJet(solution.Parameters.Min, SplineKnotSide.Right).Position;
                await Assert.That(Distance(analytic, location)).IsLessThanOrEqualTo(tolerance).Because(label);
            }
            foreach (var solution in reversedSolutions)
            {
                var analytic = reverse.EvaluateJet(solution.Parameters.Min, SplineKnotSide.Right).Position;
                await Assert.That(Distance(analytic, location)).IsLessThanOrEqualTo(tolerance).Because(label);
            }
            var forward = curve.EvaluateJet(AtFraction(forwardStart, forwardEnd, fraction), SplineKnotSide.Right).Position;
            var backward = reverse.EvaluateJet(AtFraction(reverseStart, reverseEnd, 1 - fraction), SplineKnotSide.Right).Position;
            await Assert.That(Distance(forward, backward)).IsLessThanOrEqualTo(tolerance).Because(label);
        }
    }

    private static double AtFraction(double min, double max, double fraction) =>
        fraction == 1 ? max : min + fraction * (max - min);

    private static double Distance(Point3d first, Point3d second) =>
        double.Hypot(double.Hypot(first.X - second.X, first.Y - second.Y), first.Z - second.Z);
}
