// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the joining, editing, length, point-drop, and plane-cut blocks of my_test_curve_interface in USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class CurveInterfaceTests
{
    [Test]
    public async Task Should_satisfy_the_original_curve_interface()
    {
        const double tolerance = 1e-12;
        var interpolated = Interpolate(0, 0, 4);
        var second = Interpolate(8, 4, 4);
        var defaultJoin = interpolated.JoinWith(second, CurveEnd.End, CurveEnd.Start);
        await Assert.That(defaultJoin is not null).IsTrue();
        await Assert.That(defaultJoin!.DomainEnd).IsEqualTo(2d);
        var third = Interpolate(16, 8, 8);
        var explicitJoin = defaultJoin.JoinWith(third, CurveEnd.End, CurveEnd.Start, .01);
        await Assert.That(explicitJoin is not null).IsTrue();
        await Assert.That(explicitJoin!.Evaluate(3)).IsEqualTo(new Point3d(24, 16, 0));

        var chain = BSplineCurve.Join([new(interpolated), new(second), new(Interpolate(16, 8, 4))]);
        await Assert.That(chain is not null).IsTrue();
        await Assert.That(chain!.Weights.Length).IsEqualTo(0);
        await Assert.That(chain.Degree).IsEqualTo(3);
        await Assert.That(chain.ControlPoints.Length).IsEqualTo(10);
        await Assert.That(chain.ControlPoints[3].X).IsEqualTo(8d);
        var knots = chain.Knots.ToArray();
        await Assert.That(knots.Length).IsEqualTo(14);
        await Assert.That(knots.Distinct().Count()).IsEqualTo(4);
        await Assert.That(knots.Distinct().ElementAt(1)).IsEqualTo(1d);
        await Assert.That(knots.Count(value => value == 1)).IsEqualTo(3);
        var jet = chain.EvaluateWithDerivative(.5, SplineKnotSide.Left);
        await Assert.That(Math.Abs(jet.Derivative.Y - 13)).IsLessThanOrEqualTo(tolerance);
        await Assert.That(Math.Abs(jet.Point.Y - 2)).IsLessThanOrEqualTo(tolerance);

        var trimmed = chain.Extract(new(0, 2));
        await Assert.That(trimmed.Knots.Length).IsEqualTo(11);
        trimmed = trimmed.Extract(new(1, 2));
        await Assert.That(trimmed.Knots.Length).IsEqualTo(8);
        var weightedCut = chain.ToHomogeneousCurve().Extract(new(0, 2));
        await Assert.That(weightedCut.Knots.Length).IsEqualTo(11);
        weightedCut = weightedCut.Extract(new(1, 2));
        await Assert.That(weightedCut.Knots.SequenceEqual(trimmed.Knots)).IsTrue();
        await Assert.That(Math.Abs(weightedCut.Evaluate(1.5).Y - 6)).IsLessThanOrEqualTo(tolerance);
        var edited = trimmed.Reparameterize(new(0, 1));
        await Assert.That(Math.Abs(edited.Evaluate(.5).Y - 6)).IsLessThanOrEqualTo(tolerance);
        edited = edited.Reparameterize(new(2, 4));
        await Assert.That(Math.Abs(edited.Evaluate(3).Y - 6)).IsLessThanOrEqualTo(tolerance);
        var reversed = edited.Reverse();
        await Assert.That(Math.Abs(reversed.Evaluate(reversed.DomainStart).Y - 8)).IsLessThanOrEqualTo(tolerance);

        var scaled = interpolated.Reparameterize(new(5, 7));
        var controls = scaled.ControlPoints.ToArray();
        controls[1] = scaled.Evaluate(6);
        await Assert.That(Math.Abs(controls[1].Y - 2)).IsLessThanOrEqualTo(tolerance);

        var curve = BSplineCurve.FromControlNet(scaled.Degree, controls, scaled.Knots);
        var target = curve.Evaluate(6);
        await Assert.That(Math.Abs(target.Y - 4.5)).IsLessThanOrEqualTo(tolerance);
        await Assert.That(Math.Abs(curve.GetArcLength(relativeTolerance: 1e-6) - 11.888509121634552)).IsLessThanOrEqualTo(1e-6);

        var drop = curve.DropPoint(target, new(DistanceTolerance: .001), new(5, 7));
        await Assert.That(drop.Solution.HasValue).IsTrue();
        var result = drop.Solution.GetValueOrDefault();
        await Assert.That(Math.Abs(result.Parameters.Min - 6)).IsLessThanOrEqualTo(tolerance);
        await Assert.That(result.Distance).IsLessThanOrEqualTo(tolerance);

        var pieces = curve.CutWithPlane(new(target, new(1, 0, 0)));
        await Assert.That(pieces.Length).IsEqualTo(1);
        var piece = pieces.Single();
        await Assert.That(Math.Abs(piece.DomainStart - 6)).IsLessThanOrEqualTo(tolerance);
        await Assert.That(piece.DomainEnd).IsEqualTo(7d);
    }

    private static BSplineCurve Interpolate(double x, double y, double rise) =>
        BSplineCurve.Interpolate([new(x, y, 0), new(x + 4, y, 0), new(x + 4, y + rise, 0), new(x + 8, y + rise, 0)],
            parameterization: SplineInterpolationParameterization.ChordLength);
}
