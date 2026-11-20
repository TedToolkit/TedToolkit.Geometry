// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// The insufficient-control-points regression adapts TestSmCreateCanonicalCurve
// from NVIDIA usd-brep v1.0.2, tests/SM_API_test/src/TestSmCurves.cpp.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class ConstructorTests
{
    /// <summary>Rejects the insufficient control point count from SMLib's canonical curve regression.</summary>
    [Test]
    public async Task Should_reject_a_degree_at_least_the_control_point_count()
    {
        Action construct = () => _ = new BSplineCurve(
            3, [new(0, 0, 0), new(1, 0, 0)], [0, 0, 0, 0, 1, 1, 1, 1]);

        await Assert.That(construct).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Requires positive finite weights when constructing a rational curve.</summary>
    [Test]
    [Arguments(0.0)]
    [Arguments(-1.0)]
    [Arguments(double.NaN)]
    [Arguments(double.PositiveInfinity)]
    public async Task Should_reject_invalid_weights(double weight)
    {
        Action construct = () => _ = new BSplineCurve(
            1, [new(0, 0, 0), new(1, 0, 0)], [0, 0, 1, 1], [1, weight]);

        await Assert.That(construct).Throws<ArgumentException>();
    }

    /// <summary>Rejects malformed knot counts, domains, ordering, and multiplicities.</summary>
    [Test]
    [Arguments(0, 0, 0, 1, 1)]
    [Arguments(0, 0, 0, 0, 0, 0, 0)]
    [Arguments(0, 0, 0, -1, 1, 1, 1)]
    [Arguments(0, 0, 0, double.NaN, 1, 1, 1)]
    [Arguments(0, 0, 0, 0, 1, 1, 1)]
    [Arguments(0, 0, 0.1, 0.5, 1, 1, 1)]
    public async Task Should_reject_invalid_knots(params double[] knots)
    {
        Action construct = () => _ = new BSplineCurve(
            2, [new(0, 0, 0), new(1, 1, 0), new(2, 1, 0), new(3, 0, 0)], knots);

        await Assert.That(construct).Throws<ArgumentException>();
    }

    /// <summary>Rejects an interior knot whose multiplicity would make the curve discontinuous.</summary>
    [Test]
    public async Task Should_reject_interior_multiplicity_above_the_degree()
    {
        Action construct = () => _ = new BSplineCurve(
            2, [new(0, 0, 0), new(1, 1, 0), new(2, 1, 0), new(3, 0, 0), new(4, 1, 0), new(5, 0, 0)],
            [0, 0, 0, 0.5, 0.5, 0.5, 1, 1, 1]);

        await Assert.That(construct).Throws<ArgumentException>();
    }

    /// <summary>Preserves the constructed curve when the caller edits the source arrays.</summary>
    [Test]
    public async Task Should_copy_the_curve_data()
    {
        Point3d[] points = [new(0, 0, 0), new(2, 2, 2)];
        double[] knots = [0, 0, 1, 1];
        double[] weights = [1, 1];
        var curve = new BSplineCurve(1, points, knots, weights);

        points[0] = new(4, 4, 4);
        knots[0] = knots[1] = -1;
        weights[0] = 4;

        await Assert.That(curve.DomainStart).IsEqualTo(0.0);
        await Assert.That(curve.Evaluate(0.5)).IsEqualTo(new Point3d(1, 1, 1));
    }
}
