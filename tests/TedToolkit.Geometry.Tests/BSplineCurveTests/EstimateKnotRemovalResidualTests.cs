// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class EstimateKnotRemovalResidualTests
{
    /// <summary>Replays the pinned cubic's inserted knot and checks the original knot's nonzero residual.</summary>
    [Test]
    public async Task Should_distinguish_the_pinned_cubics_original_and_inserted_knots()
    {
        // SolidCore nurbs/crv_tool/p1.rs::remove_knot_max_err_zero_for_inserted_knot.
        var original = Cubic();
        var inserted = original.InsertKnot(.25);
        var originalResidual = original.EstimateKnotRemovalResidual(.5);
        var insertedResidual = inserted.EstimateKnotRemovalResidual(.25);

        await Assert.That(originalResidual).IsEqualTo(Math.Sqrt(38.25)).Within(1e-12);
        await Assert.That(insertedResidual).IsLessThan(1e-12);
        await Assert.That(DuplicateSurfaceRows(original).EstimateKnotRemovalResidual(SurfaceParameterAxis.U, .5))
            .IsEqualTo(originalResidual);
        await Assert.That(DuplicateSurfaceRows(inserted).EstimateKnotRemovalResidual(SurfaceParameterAxis.U, .25))
            .IsEqualTo(insertedResidual);
    }

    /// <summary>Checks the contribution of the rational weight and the effect of scaling all weights.</summary>
    [Test]
    public async Task Should_measure_the_authored_homogeneous_coordinates_for_rational_knots()
    {
        Point3d[] controls = [default, new(2, 1, 0), new(2, 0, 0)];
        double[] knots = [0, 0, .5, 1, 1];
        var source = new BSplineCurve(1, controls, knots, [1, 3, 3]);
        var scaled = new BSplineCurve(1, controls, knots, [2, 6, 6]);

        // The residual vector is (3, 3, 0, 1) in the authored homogeneous controls.
        await Assert.That(source.EstimateKnotRemovalResidual(.5)).IsEqualTo(Math.Sqrt(19)).Within(1e-12);
        await Assert.That(scaled.EstimateKnotRemovalResidual(.5)).IsEqualTo(2 * Math.Sqrt(19)).Within(1e-12);
    }

    /// <summary>Checks two rational curve rows against the maximum captured for the native surface.</summary>
    [Test]
    public async Task Should_match_the_frozen_rational_residual_over_native_surface_rows()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        var expected = native["surface-edit-rational-residuals"][0];
        var maximum = 0d;
        // Native spline_surface_editing.rs uses U rows at V indices 1 and 2, inclusively.
        for (var j = 1; j <= 2; j++)
        {
            var points = new Point3d[5];
            var weights = new double[5];
            for (var i = 0; i < points.Length; i++)
            {
                points[i] = new(i, j, Math.Sin(i * .7 - j * .3));
                weights[i] = 1 + (i + 2 * j) % 5 / 4d;
            }
            var curve = new BSplineCurve(3, points, [0, 0, 0, 0, .4, 1, 1, 1, 1], weights);
            maximum = Math.Max(maximum, curve.EstimateKnotRemovalResidual(.4));
        }
        await Assert.That(maximum).IsEqualTo(expected).Within(1e-12);
    }

    /// <summary>Requires an exact interior knot and rejects active boundaries and nonfinite inputs.</summary>
    [Test]
    public async Task Should_refuse_absent_or_out_of_domain_knots()
    {
        var source = Cubic();
        await Assert.That(() => source.EstimateKnotRemovalResidual(Math.BitIncrement(.5)))
            .Throws<ArgumentException>();
        foreach (var parameter in new[] { -1d, 0, 1, 2, double.NaN })
            await Assert.That(() => source.EstimateKnotRemovalResidual(parameter)).Throws<ArgumentOutOfRangeException>();
    }

    private static BSplineCurve Cubic() => new(3,
        [new(0, 0, 0), new(1, 2, 0), new(2, -1, 1), new(3, 3, .5), new(4, 0, 2)],
        [0, 0, 0, 0, .5, 1, 1, 1, 1]);

    private static BSplineSurface DuplicateSurfaceRows(BSplineCurve curve)
    {
        var controls = new Point3d[2 * curve.ControlPoints.Length];
        for (var i = 0; i < curve.ControlPoints.Length; i++)
            controls[2 * i] = controls[2 * i + 1] = curve.ControlPoints[i];
        return new(curve.Degree, 1, controls, curve.Knots, [0, 0, 1, 1]);
    }
}
