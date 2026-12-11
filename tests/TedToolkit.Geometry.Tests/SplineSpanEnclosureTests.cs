// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Compares the measured section enclosures with independent rational-curve jets.

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineSpanEnclosureTests
{
    [Test]
    public async Task Should_enclose_exact_derivatives_on_either_side_of_a_nonuniform_interior_knot()
    {
        var curve = new BSplineCurve(2, [new(0, 0, 0), new(2, 0, 0), new(5, 0, 0), new(13, 0, 0)],
            [0, 0, 0, 1, 3, 3, 3]);
        // On the second span x = 3 + 2*(t-1) + 1.5*(t-1)^2.
        foreach (var (span, t, order, exact) in new[]
        {
            (3, 2d, 0, 6.5), (3, 2d, 1, 5d), (3, 2d, 2, 3d), (3, 2d, 3, 0d),
            (2, 1d, 2, -2d), (3, 1d, 2, 3d),
        })
        {
            await Assert.That(curve.TryGetSpanDerivativeEnclosure(span, new(t, t), order,
                out var box, out var failure)).IsTrue();
            await Assert.That(failure).IsNull();
            await Assert.That(box.Contains(new Point3d(exact, 0, 0))).IsTrue();
            await Assert.That(box.Max.X - box.Min.X).IsLessThan(1e-11);
        }
    }

    [Test]
    public async Task Should_enclose_a_rational_quarter_circle_and_its_first_three_derivatives()
    {
        var curve = new BSplineCurve(2, [new(11, 4, -5), new(11, 7, -5), new(8, 7, -5)],
            [0, 0, 0, 1, 1, 1], [1, Math.Sqrt(.5), 1]);
        foreach (var (lo, hi) in new[] { (0d, .125), (.43, .47), (.875, 1d), (.5, .5) })
        for (var order = 0; order <= 3; order++)
        {
            await Assert.That(curve.TryGetSpanDerivativeEnclosure(2, new(lo, hi), order, out var box, out var failure)).IsTrue();
            await Assert.That(failure).IsNull();
            for (var i = 0; i <= 32; i++)
            {
                var jet = curve.EvaluateJet(double.Lerp(lo, hi, i / 32d), SplineKnotSide.Right);
                var point = order switch
                {
                    0 => jet.Position,
                    1 => jet.FirstDerivative.AsPoint(),
                    2 => jet.SecondDerivative.AsPoint(),
                    _ => jet.ThirdDerivative!.Value.AsPoint(),
                };
                await Assert.That(box.Contains(point, 1e-12)).IsTrue();
            }
        }
    }

    [Test]
    public async Task Should_choose_the_one_sided_derivative_and_refuse_an_interval_crossing_the_knot()
    {
        var curve = new BSplineCurve(1, [new(0, 0, 0), new(2, 0, 0), new(2, 3, 0)], [0, 0, 1, 2, 2]);
        await Assert.That(curve.TryGetSpanDerivativeEnclosure(1, new(1, 1), 1, out var left, out _)).IsTrue();
        await Assert.That(curve.TryGetSpanDerivativeEnclosure(2, new(1, 1), 1, out var right, out _)).IsTrue();
        await Assert.That(left.Contains(new Point3d(2, 0, 0)) && !left.Contains(new Point3d(0, 3, 0))).IsTrue();
        await Assert.That(right.Contains(new Point3d(0, 3, 0)) && !right.Contains(new Point3d(2, 0, 0))).IsTrue();
        await Assert.That(curve.TryGetSpanDerivativeEnclosure(1, new(.9, 1.1), 0, out var box, out var reason)).IsFalse();
        await Assert.That(reason).IsEqualTo(SplineSpanEnclosureFailure.NoSpanCoversInterval);
        await Assert.That(box).IsEqualTo(Bounds3d.Empty);
    }

    [Test]
    public async Task Should_refuse_a_weight_that_cannot_be_certified_on_the_wide_interval()
    {
        var curve = new BSplineCurve(3, [new(0, 0, 0), new(1, 2, 0), new(2, -1, 0), new(3, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1], [1, 1000, 1, 1]);
        await Assert.That(curve.TryGetSpanDerivativeEnclosure(3, new(0, 1), 1, out _, out var failure)).IsFalse();
        await Assert.That(failure).IsEqualTo(SplineSpanEnclosureFailure.CurveWeightNotProvedPositive);
        await Assert.That(curve.TryGetSpanDerivativeEnclosure(3, new(.45, .55), 1, out var box, out failure)).IsTrue();
        await Assert.That(failure).IsNull();
        await Assert.That(box.Contains(curve.EvaluateJet(.5, SplineKnotSide.Right).FirstDerivative.AsPoint())).IsTrue();
    }

    [Test]
    public async Task Should_preserve_polynomial_cancellation_before_bounding_the_remainder()
    {
        var linear = CubicTaylorModel.Affine(1, 1);
        var t = CubicTaylorModel.Affine(0, 1);
        var quadratic = CubicTaylorModel.Affine(1, 2) + t * t;
        await Assert.That((linear * linear - quadratic).Range().Magnitude).IsLessThan(1e-14);
        var fourth = (t * t) * (t * t);
        await Assert.That(fourth.Range().Low <= 0 && fourth.Range().High >= 1 && fourth.Range().Low > -1e-12).IsTrue();
        await Assert.That(linear.TryPositiveReciprocal(out _)).IsFalse();
    }
}
