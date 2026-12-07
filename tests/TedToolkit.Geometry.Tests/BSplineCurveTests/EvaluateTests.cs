// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts TestSmCreateArc in tests/SM_API_test/src/TestSmCurves.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class EvaluateTests
{
    /// <summary>Evaluates the exact affine solution on a shifted domain, including both endpoints.</summary>
    [Test]
    [Arguments(-2.0, 1.0)]
    [Arguments(0.0, 3.0)]
    [Arguments(2.0, 5.0)]
    public async Task Should_evaluate_a_line_on_its_natural_domain(double parameter, double x)
    {
        var curve = new BSplineCurve(1, [new(1, 2, 3), new(5, 6, 7)], [-2, -2, 2, 2]);

        await Assert.That(curve.Evaluate(parameter)).IsEqualTo(new Point3d(x, x + 1, x + 2));
    }

    /// <summary>Constructs the two-span circular arc and checks evaluation errors through the managed entry points.</summary>
    [Test]
    public async Task Should_reject_parameters_outside_the_created_arcs_closed_domain()
    {
        var curve = new CircularArc3d(new(default, 10), 0, 3 * Math.PI / 4).ToBSplineCurve();

        await Assert.That(curve.Degree).IsEqualTo(2);
        await Assert.That(curve.ControlPoints.Length).IsEqualTo(5);
        foreach (var parameter in new[] { double.NaN, double.NegativeInfinity, double.PositiveInfinity, -1, curve.DomainEnd + 1 })
        {
            Action evaluate = () => _ = curve.Evaluate(parameter);
            Action differentiate = () => _ = curve.EvaluateWithDerivative(parameter);
            await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
            await Assert.That(differentiate).Throws<ArgumentOutOfRangeException>();
        }
    }
}
