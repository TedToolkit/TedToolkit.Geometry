// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// The invalid grid cases adapt TestSmCreateSurface in USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class ConstructorTests
{
    /// <summary>Rejects the undersized bicubic U and V grids from SMLib's surface regression.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_reject_an_undersized_control_grid(bool shortU)
    {
        double[] shortKnots = [0, 0, 0, 1, 1, 1];
        double[] longKnots = [0, 0, 0, 0, 0.25, 0.5, 0.75, 1, 1, 1, 1];
        Action construct = () => _ = new BSplineSurface(
            3, 3, new Point3d[14], shortU ? shortKnots : longKnots, shortU ? longKnots : shortKnots);

        await Assert.That(construct).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Rejects a control net that disagrees with the dimensions implied by its knots.</summary>
    [Test]
    public async Task Should_reject_a_mismatched_control_grid()
    {
        Action construct = () => _ = new BSplineSurface(
            1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

        await Assert.That(construct).Throws<ArgumentException>();
    }

    /// <summary>Rejects nonpositive and nonfinite weights in a rational surface.</summary>
    [Test]
    [Arguments(0.0)]
    [Arguments(double.NaN)]
    public async Task Should_reject_an_invalid_surface_weight(double weight)
    {
        Action construct = () => _ = new BSplineSurface(
            1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], [1, 1, 1, weight]);

        await Assert.That(construct).Throws<ArgumentException>();
    }

    /// <summary>Preserves the surface when the caller edits its control net, knots, or weights.</summary>
    [Test]
    public async Task Should_copy_the_surface_data()
    {
        Point3d[] points = [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)];
        double[] knots = [0, 0, 1, 1];
        double[] weights = [1, 1, 1, 1];
        var surface = new BSplineSurface(1, 1, points, knots, knots, weights);

        points[0] = new(4, 4, 4);
        knots[0] = knots[1] = -1;
        weights[3] = 4;

        await Assert.That(surface.DomainU).IsEqualTo((0.0, 1.0));
        await Assert.That(surface.DomainV).IsEqualTo((0.0, 1.0));
        await Assert.That(surface.Evaluate(0.5, 0.5)).IsEqualTo(new Point3d(0.5, 0.5, 0));
    }
}
