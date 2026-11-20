// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// The NaN and out-of-domain regressions adapt TestSmCreateArc from NVIDIA
// usd-brep v1.0.2, tests/SM_API_test/src/TestSmCurves.cpp.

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

    /// <summary>Rejects nonfinite and out-of-domain parameters through both managed entry points.</summary>
    [Test]
    [Arguments(double.NaN)]
    [Arguments(double.NegativeInfinity)]
    [Arguments(double.PositiveInfinity)]
    [Arguments(-1.0)]
    [Arguments(2.0)]
    public async Task Should_reject_parameters_outside_the_closed_domain(double parameter)
    {
        var curve = new BSplineCurve(1, [new(0, 0, 0), new(1, 0, 0)], [0, 0, 1, 1]);
        Action evaluate = () => _ = curve.Evaluate(parameter);
        Action differentiate = () => _ = curve.EvaluateWithDerivative(parameter);

        await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
        await Assert.That(differentiate).Throws<ArgumentOutOfRangeException>();
    }
}
