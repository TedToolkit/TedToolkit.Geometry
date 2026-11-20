// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// The unequal knot-vector case adapts my_test_bspline_surface_component_ctor in USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class EvaluateTests
{
    /// <summary>Retains and uses the longer V knot vector from the upstream component constructor regression.</summary>
    [Test]
    public async Task Should_carry_the_independent_v_knot_domain_into_evaluation()
    {
        var surface = new BSplineSurface(
            1, 3,
            [
                new(0, 0, 0), new(0, 1, 0), new(0, 2, 0), new(0, 3, 0),
                new(1, 0, 0.5), new(1, 1, 0.5), new(1, 2, 0.5), new(1, 3, 0.5),
            ],
            [0, 0, 1, 1], [0, 0, 0, 0, 2, 2, 2, 2]);

        await Assert.That(surface.DomainU).IsEqualTo((0.0, 1.0));
        await Assert.That(surface.DomainV).IsEqualTo((0.0, 2.0));
        await Assert.That(surface.Evaluate(0.5, 1.0)).IsEqualTo(new Point3d(0.5, 1.5, 0.25));
    }

    /// <summary>Rejects each nonfinite or out-of-domain coordinate independently.</summary>
    [Test]
    [Arguments(double.NaN, 0.0)]
    [Arguments(0.0, double.PositiveInfinity)]
    [Arguments(-1.0, 0.0)]
    [Arguments(0.0, 2.0)]
    public async Task Should_reject_an_invalid_uv_pair(double u, double v)
    {
        var surface = new BSplineSurface(
            1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        Action evaluate = () => _ = surface.Evaluate(u, v);
        Action differentiate = () => _ = surface.EvaluateWithDerivatives(u, v);

        await Assert.That(evaluate).Throws<ArgumentOutOfRangeException>();
        await Assert.That(differentiate).Throws<ArgumentOutOfRangeException>();
    }
}
