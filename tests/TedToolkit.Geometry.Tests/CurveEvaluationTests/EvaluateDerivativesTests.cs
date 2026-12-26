// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests.CurveEvaluationTests;

internal sealed class EvaluateDerivativesTests
{
    private static readonly Vector3d Sentinel = new(7, 8, 9);

    /// <summary>Evaluates the pinned Hermite cubic and writes zeros up to the shared order limit.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(3)]
    [Arguments(6)]
    [Arguments(64)]
    public async Task Should_evaluate_the_pinned_Hermite_fixture_through_order_sixty_four(int order)
    {
        var curve = PinnedHermite();
        var buffer = MakeBuffer(order);
        var point = CurveEvaluation.EvaluateDerivatives(curve, .5, buffer, SplineKnotSide.Left);
        await Assert.That(point).IsEqualTo(new Point3d(1.5, .875, 0));
        if (order == 0)
            return;
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(4, 1.25, 0));
        await Assert.That(buffer[1]).IsEqualTo(new Vector3d(0, -3, 0));
        await Assert.That(buffer[2]).IsEqualTo(new Vector3d(-24, -6, 0));
        await Assert.That(buffer.Skip(3).All(value => value == default)).IsTrue();
    }

    /// <summary>Returns the pinned straight offset with native zero padding after its three computed orders.</summary>
    [Test]
    public async Task Should_fill_the_native_offset_output_without_changing_its_specialized_api()
    {
        var curve = PinnedOffset();
        var buffer = MakeBuffer(64);
        var point = CurveEvaluation.EvaluateDerivatives(curve, .25, buffer, SplineKnotSide.Left);
        await Assert.That(point).IsEqualTo(new Point3d(.25, -.5, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(buffer.Skip(1).All(value => value == default)).IsTrue();

        var specialized = MakeBuffer(4);
        await Assert.That(() => curve.EvaluateDerivatives(.25, specialized)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(specialized.All(value => value == Sentinel)).IsTrue();
    }

    /// <summary>Rejects order sixty-five before evaluation or any destination writes.</summary>
    [Test]
    public async Task Should_reject_an_excessive_order_without_altering_the_destination()
    {
        foreach (var curve in new ICurve3d[] { PinnedHermite(), PinnedOffset() })
        {
            var buffer = MakeBuffer(65);
            var error = await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, double.NaN, buffer))
                .Throws<ArgumentOutOfRangeException>();
            await Assert.That(error!.ParamName).IsEqualTo("derivatives");
            await Assert.That(buffer.All(value => value == Sentinel)).IsTrue();
        }
        var invalidParameter = MakeBuffer(4);
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(PinnedHermite(), -1, invalidParameter))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(invalidParameter.All(value => value == Sentinel)).IsTrue();
    }

    /// <summary>Preserves the full destination when a requested higher derivative overflows.</summary>
    [Test]
    public async Task Should_preserve_the_destination_when_a_requested_Hermite_derivative_overflows()
    {
        var endX = double.MaxValue / 2;
        var curve = new HermiteCurve3d(default, default, new(endX, 0, 0), default);
        var firstOnly = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, firstOnly)).IsEqualTo(new Point3d(endX / 2, 0, 0));
        await Assert.That(firstOnly[0]).IsEqualTo(new Vector3d(1.5 * endX, 0, 0));

        var throughThird = MakeBuffer(3);
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, throughThird)).Throws<ArithmeticException>();
        await Assert.That(throughThird.All(value => value == Sentinel)).IsTrue();
    }

    /// <summary>Retains the smaller curve and surface order limits and the exact rational fifth derivative.</summary>
    [Test]
    public async Task Should_enforce_the_spline_and_isocurve_order_limits()
    {
        // Cartesian x = 2t/(1+t); differentiate 2 - 2/(1+t) at t=1/2.
        var spline = new BSplineCurve(1, [default, new(1, 0, 0)], [0, 0, 1, 1], [1, 2]);
        double[] exact = [8d / 9, -32d / 27, 64d / 27, -512d / 81, 5120d / 243];
        foreach (var curve in new ICurve3d[] { spline, spline.ToHomogeneousCurve() })
        {
            var buffer = MakeBuffer(5);
            var point = CurveEvaluation.EvaluateDerivatives(curve, .5, buffer);
            await Assert.That(point.X).IsEqualTo(2d / 3).Within(1e-14);
            for (var i = 0; i < exact.Length; i++)
                await Assert.That(buffer[i].X).IsEqualTo(exact[i]).Within(1e-13);
            await RefusesWithoutWriting(curve, 6);
        }
        var patch = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);
        var iso = new SurfaceIsoCurve3d(patch, SurfaceParameterAxis.U, .25);
        var partials = MakeBuffer(4);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(iso, .5, partials)).IsEqualTo(new Point3d(.25, .5, 0));
        await Assert.That(partials[0]).IsEqualTo(new Vector3d(0, 1, 0));
        await Assert.That(partials.Skip(1).All(value => value == default)).IsTrue();
        await RefusesWithoutWriting(iso, 5);
    }

    /// <summary>Uses the span starting at a positional break only for the ordinary dispatcher point request.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_use_the_native_ordinary_spline_point_side_at_a_positional_break(bool useHomogeneous)
    {
        // The pinned capture recipe in SolidCraftCore/src/rational_rims.rs authors this control net.
        // The native point evaluator takes the span starting at the break; projecting its first control gives (10, 4, 0).
        double[] knots = [0, 0, .5, .5, 1, 1];
        var left = new Point3d(2, 4, 0);
        var right = new Point3d(10, 4, 0);
        ICurve3d curve = useHomogeneous
            ? new HomogeneousBSplineCurve(1,
                [new(default, 1), new(new(1, 2, 0), .5), new(new(5, 2, 0), .5), new(new(6, 0, 0), 1)], knots)
            : BSplineCurve.FromControlNet(1, [default, left, right, new(6, 0, 0)], knots, [1, .5, .5, 1]);

        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, [], SplineKnotSide.Left)).IsEqualTo(right);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, [], SplineKnotSide.Right)).IsEqualTo(right);
        await Assert.That(curve.Evaluate(.5, SplineKnotSide.Left)).IsEqualTo(left);
        await Assert.That(curve.Evaluate(.5, SplineKnotSide.Right)).IsEqualTo(right);

        var first = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, first, SplineKnotSide.Left)).IsEqualTo(left);
        await Assert.That(first[0]).IsEqualTo(new Vector3d(8, 16, 0));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, first, SplineKnotSide.Right)).IsEqualTo(right);
        await Assert.That(first[0]).IsEqualTo(new Vector3d(-16, -16, 0));
    }

    /// <summary>Lifts the requested orders through a bilinear support and pads the remaining slots.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(64)]
    public async Task Should_evaluate_curve_on_surface_requested_orders_and_native_padding(int order)
    {
        // S(u, v) = (u, v, uv), with UV(t) = (t², t).
        var surface = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 1)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var uv = new BSplineCurve(2, [default, new(0, .5, 0), new(1, 1, 0)], [0, 0, 0, 1, 1, 1]);
        var buffer = MakeBuffer(order);
        var point = CurveEvaluation.EvaluateDerivatives(new CurveOnSurface(surface, uv), .5, buffer);
        await Assert.That(point).IsEqualTo(new Point3d(.25, .5, .125));

        Vector3d[] exact = [new(1, 1, .75), new(2, 0, 3), new(0, 0, 6)];
        for (var i = 0; i < Math.Min(order, exact.Length); i++)
            await Assert.That(buffer[i]).IsEqualTo(exact[i]);
        await Assert.That(buffer.Skip(exact.Length).All(value => value == default)).IsTrue();
    }

    /// <summary>Passes the caller's side to both surface axes even when U moves backward or a UV endpoint intervenes.</summary>
    [Test]
    public async Task Should_forward_the_requested_side_to_both_surface_axes()
    {
        double[] x = [0, 1, 3], y = [0, 2, 6], knots = [0, 0, .5, 1, 1];
        var controls = new Point3d[9];
        for (var u = 0; u < x.Length; u++)
            for (var v = 0; v < y.Length; v++)
                controls[u * y.Length + v] = new(x[u], y[v], 0);
        var surface = new BSplineSurface(1, 1, controls, knots, knots);
        var crossing = new CurveOnSurface(surface, new BSplineCurve(1, [new(1, 0, 0), new(0, 1, 0)], [0, 0, 1, 1]));
        var buffer = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(crossing, .5, buffer, SplineKnotSide.Left))
            .IsEqualTo(new Point3d(1, 2, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(-2, 4, 0));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(crossing, .5, buffer, SplineKnotSide.Right))
            .IsEqualTo(new Point3d(1, 2, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(-4, 8, 0));
        await Assert.That(crossing.EvaluateWithDerivative(.5, SplineKnotSide.Left).Derivative).IsEqualTo(new Vector3d(-4, 4, 0));

        var startsAtKnot = new CurveOnSurface(surface,
            new BSplineCurve(1, [new(.5, .5, 0), new(.75, .75, 0)], [0, 0, 1, 1]));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(startsAtKnot, 0, buffer, SplineKnotSide.Left))
            .IsEqualTo(new Point3d(1, 2, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(.5, 1, 0));
        await Assert.That(startsAtKnot.EvaluateWithDerivative(0, SplineKnotSide.Left).Derivative).IsEqualTo(new Vector3d(1, 2, 0));
    }

    /// <summary>Uses the native UV point limit at order zero and the requested UV limit at positive orders.</summary>
    [Test]
    public async Task Should_use_the_native_fixed_uv_break_position_at_order_zero()
    {
        var uv = BSplineCurve.FromControlNet(1,
            [new(0, .5, 0), new(.25, .5, 0), new(.75, .5, 0), new(1, .5, 0)], [0, 0, .5, .5, 1, 1]);
        var curve = new CurveOnSurface(AffinePatch(1), uv);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, [], SplineKnotSide.Left))
            .IsEqualTo(new Point3d(.75, .5, 0));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, [], SplineKnotSide.Right))
            .IsEqualTo(new Point3d(.75, .5, 0));
        var buffer = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, buffer, SplineKnotSide.Left))
            .IsEqualTo(new Point3d(.25, .5, 0));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, buffer, SplineKnotSide.Right))
            .IsEqualTo(new Point3d(.75, .5, 0));
    }

    /// <summary>Uses native natural-domain clipping without suppressing the unclipped UV rate.</summary>
    [Test]
    public async Task Should_lift_the_raw_uv_rate_at_the_clamped_surface_sample()
    {
        var uv = new BSplineCurve(1, [new(-.5, .5, 0), new(.5, .5, 0)], [0, 0, 1, 1]);
        var curve = new CurveOnSurface(AffinePatch(1), uv, new Bounds2d(.25, 0, .75, 1));
        var buffer = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .25, buffer)).IsEqualTo(new Point3d(0, .5, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .625, buffer)).IsEqualTo(new Point3d(.125, .5, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(1, 0, 0));
        await Assert.That(curve.EvaluateWithDerivative(.625)).IsEqualTo((new Point3d(.25, .5, 0), default(Vector3d)));

        var continued = new CurveOnSurface(AffinePatch(1), uv, new Bounds2d(-1, 0, 1, 1), continueEndSpans: true);
        await Assert.That(continued.Evaluate(.25)).IsEqualTo(new Point3d(-.25, .5, 0));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(continued, .25, buffer)).IsEqualTo(new Point3d(0, .5, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(1, 0, 0));
    }

    /// <summary>Uses the exterior knots of an unclamped surface as the natural clipping boundaries.</summary>
    [Test]
    public async Task Should_continue_the_surface_end_span_to_its_exterior_knot()
    {
        var surface = BSplineSurface.CreateUnclamped(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [-1, 0, 1, 2], [0, 0, 1, 1]);
        var uv = new BSplineCurve(1, [new(-1.5, .5, 0), new(.5, .5, 0)], [0, 0, 1, 1]);
        var curve = new CurveOnSurface(surface, uv);
        var buffer = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .625, buffer)).IsEqualTo(new Point3d(-.25, .5, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(2, 0, 0));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .125, buffer)).IsEqualTo(new Point3d(-1, .5, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(2, 0, 0));
    }

    /// <summary>Refuses a terminal-span choice the managed and native knot searches resolve differently.</summary>
    [Test]
    public async Task Should_refuse_a_surface_endpoint_whose_terminal_span_the_native_search_skips()
    {
        var shortSpan = Math.ScaleB(1, -44);
        var surface = new BSplineSurface(1, 1,
            [default, new(0, 1, 0), new(shortSpan, 0, 0), new(shortSpan, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, shortSpan, 1, 1], [0, 0, 1, 1]);
        var uv = new BSplineCurve(1, [new(0, .5, 0), new(1, .5, 0)], [0, 0, 1, 1]);
        var curve = new CurveOnSurface(surface, uv);
        await Assert.That(curve.Evaluate(0)).IsEqualTo(new Point3d(0, .5, 0));

        var buffer = MakeBuffer(1);
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, 0, [])).Throws<NotSupportedException>();
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, 0, buffer)).Throws<NotSupportedException>();
        await Assert.That(buffer[0]).IsEqualTo(Sentinel);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, shortSpan / 2, buffer))
            .IsEqualTo(new Point3d(shortSpan / 2, .5, 0));
        await Assert.That(buffer[0]).IsEqualTo(new Vector3d(1, 0, 0));
    }

    /// <summary>Computes the finite lower-order lift and preserves caller storage when the third derivative overflows.</summary>
    [Test]
    public async Task Should_accept_lower_orders_when_the_curve_on_surface_third_derivative_overflows()
    {
        // The lift is x = M t³. At t=1/2 the second derivative 3M is finite and the third 6M is not.
        var m = Math.ScaleB(1, 1022);
        var uv = new BSplineCurve(3, [new(0, .5, 0), new(0, .5, 0), new(0, .5, 0), new(1, .5, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var curve = new CurveOnSurface(AffinePatch(m), uv);
        var exactPoint = new Point3d(m / 8, .5, 0);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, [])).IsEqualTo(exactPoint);
        var firstOnly = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, firstOnly)).IsEqualTo(exactPoint);
        await Assert.That(firstOnly[0]).IsEqualTo(new Vector3d(.75 * m, 0, 0));
        var throughSecond = MakeBuffer(2);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, throughSecond)).IsEqualTo(exactPoint);
        await Assert.That(throughSecond[0]).IsEqualTo(firstOnly[0]);
        await Assert.That(throughSecond[1]).IsEqualTo(new Vector3d(3 * m, 0, 0));

        foreach (var order in new[] { 3, 64 })
        {
            var buffer = MakeBuffer(order);
            await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, buffer)).Throws<ArithmeticException>();
            await Assert.That(buffer.All(value => value == Sentinel)).IsTrue();
        }
    }

    /// <summary>Writes the native Line result with zero higher derivatives.</summary>
    [Test]
    public async Task Should_write_the_affine_line_and_zero_higher_derivatives()
    {
        var derivatives = MakeBuffer(64);
        var line = new Line3d(new(1, 2, 3), new(2, 0, 0));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(line, .25, derivatives)).IsEqualTo(new Point3d(1.5, 2, 3));
        await Assert.That(derivatives[0]).IsEqualTo(new Vector3d(2, 0, 0));
        await Assert.That(derivatives.Skip(1).All(value => value == default)).IsTrue();
    }

    /// <summary>Rejects the native Composite kind while leaving its managed segment evaluation available.</summary>
    [Test]
    public async Task Should_refuse_a_composite_without_calling_its_managed_jet()
    {
        var curve = new CompositeCurve3d([new(new LineSegment3d(default, new(1, 0, 0)))]);
        await Assert.That(curve.Evaluate(.5)).IsEqualTo(new Point3d(.5, 0, 0));
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, [])).Throws<NotSupportedException>();
        var buffer = MakeBuffer(1);
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, buffer)).Throws<NotSupportedException>();
        await Assert.That(buffer.All(value => value == Sentinel)).IsTrue();
    }

    /// <summary>Replays the pinned Hermite parallel projection and preserves its zero padding.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(3)]
    [Arguments(64)]
    public async Task Should_project_the_pinned_Hermite_through_the_requested_order(int order)
    {
        // fixtures/curve.projected_curve/upstream.json::hermite_parallel_eval feeds the archived third-order row.
        var source = new HermiteCurve3d(new(-11, 2, 0), new(0, 1.5, 1), new(-11, 5, 2), new(.5, 2.5, -1));
        var curve = new ProjectedCurve3d(source, PlaneProjection3d.Parallel(default, new(0, 0, 1)));
        var derivatives = MakeBuffer(order);

        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .25, derivatives, SplineKnotSide.Right))
            .IsEqualTo(new Point3d(-11.0234375, 2.5625, 0));
        Vector3d[] expected = [new(-.15625, 2.875, 0), new(-.25, 4, 0), new(3, -12, 0)];
        for (var i = 0; i < Math.Min(order, expected.Length); i++)
            await Assert.That(derivatives[i]).IsEqualTo(expected[i]);
        await Assert.That(derivatives.Skip(3).All(value => value == default)).IsTrue();
    }

    /// <summary>Projects both one-sided third derivatives from the pinned B-spline knot rows.</summary>
    [Test]
    [Arguments(SplineKnotSide.Left, -312.5, 1500d)]
    [Arguments(SplineKnotSide.Right, 0d, -1250d)]
    public async Task Should_forward_both_sides_of_a_parallel_projected_spline_knot(SplineKnotSide side, double x, double y)
    {
        // parallel_eval_knot_right uses native Side::Right (managed Left); parallel_eval_t0.4_n3 uses native Side::Left.
        var curve = new ProjectedCurve3d(PinnedProjectionSpline(), PlaneProjection3d.Parallel(new(0, 0, -3), new(0, 0, 1)));
        var derivatives = MakeBuffer(3);

        var point = CurveEvaluation.EvaluateDerivatives(curve, .4, derivatives, side);
        await Assert.That(point.OffsetFrom(new(-6, 5, -3)).Length).IsEqualTo(0).Within(1e-12);
        await Assert.That(derivatives[0].Subtract(new(20, 0, 0)).Length).IsEqualTo(0).Within(1e-10);
        await Assert.That(derivatives[1].Subtract(new(0, 150, 0)).Length).IsEqualTo(0).Within(1e-10);
        await Assert.That(derivatives[2].Subtract(new(x, y, 0)).Length).IsEqualTo(0).Within(1e-9);
    }

    /// <summary>Projects all five permitted rational derivatives and inherits the source's refusal above five.</summary>
    [Test]
    public async Task Should_retain_the_projected_rational_source_order_limit()
    {
        // Both x and z of the source are 2t/(1+t), with nonzero derivatives through order five.
        var source = new BSplineCurve(1, [default, new(1, 0, 1)], [0, 0, 1, 1], [1, 2]);
        var curve = new ProjectedCurve3d(source, PlaneProjection3d.Parallel(new(0, 0, 3), new(0, 0, 1)));
        var derivatives = MakeBuffer(5);
        var point = CurveEvaluation.EvaluateDerivatives(curve, .5, derivatives);

        await Assert.That(point.OffsetFrom(new(2d / 3, 0, 3)).Length).IsEqualTo(0).Within(1e-14);
        double[] x = [8d / 9, -32d / 27, 64d / 27, -512d / 81, 5120d / 243];
        for (var i = 0; i < x.Length; i++)
            await Assert.That(derivatives[i].Subtract(new(x[i], 0, 0)).Length).IsEqualTo(0).Within(1e-13);
        await RefusesWithoutWriting(curve, 6);
    }

    /// <summary>Preserves the caller's buffer when a finite source derivative overflows under the stored projection.</summary>
    [Test]
    public async Task Should_preserve_the_destination_when_a_stored_parallel_projection_overflows()
    {
        // The source is z = scale * t³ and the stored native axis scales z by -3.
        var scale = Math.ScaleB(1, 1021);
        var source = new HermiteCurve3d(default, default, new(0, 0, scale), new(0, 0, 3 * scale));
        var curve = new ProjectedCurve3d(source, PlaneProjection3d.StoredParallel(default, new(0, 0, 2)));
        var finiteSource = MakeBuffer(2);
        _ = CurveEvaluation.EvaluateDerivatives(source, .5, finiteSource);
        await Assert.That(finiteSource[1]).IsEqualTo(new Vector3d(0, 0, 3 * scale));

        var firstOnly = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, firstOnly))
            .IsEqualTo(new Point3d(0, 0, -.375 * scale));
        await Assert.That(firstOnly[0]).IsEqualTo(new Vector3d(0, 0, -2.25 * scale));

        var throughSecond = MakeBuffer(2);
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, throughSecond)).Throws<ArithmeticException>();
        await Assert.That(throughSecond.All(value => value == Sentinel)).IsTrue();
    }

    /// <summary>Differentiates the perspective map on both sides of the spline knot.</summary>
    [Test]
    [Arguments(SplineKnotSide.Left, -412.6077777648102, 2003.2537570657735)]
    [Arguments(SplineKnotSide.Right, 2.4152334120474497, -1528.550976662037)]
    public async Task Should_differentiate_the_perspective_projection_at_a_spline_knot(SplineKnotSide side,
        double thirdX, double thirdY)
    {
        // At .4, the source jet is (-6, 5, .5), (20, 0, 2.5), (0, 150, 0),
        // and either (-312.5, 1500, 31.25) or (0, -1250, 0). Differentiate E + a(P - E)/g.
        var projection = PlaneProjection3d.Perspective(new(0, 0, -5), new(0, 0, 1), new(1, 2, 20));
        var curve = new ProjectedCurve3d(PinnedProjectionSpline(), projection);
        var derivatives = MakeBuffer(3);
        var position = CurveEvaluation.EvaluateDerivatives(curve, .4, derivatives, side);

        await Assert.That(position.OffsetFrom(new(-7.9743589743589745, 5.846153846153847, -5)).Length)
            .IsEqualTo(0).Within(1e-12);
        await Assert.That(derivatives[0].Subtract(new(24.490466798159105, .49309664694280303, 0)).Length)
            .IsEqualTo(0).Within(1e-10);
        await Assert.That(derivatives[1].Subtract(new(6.279606871322825, 192.43412734536992, 0)).Length).IsEqualTo(0).Within(1e-10);
        await Assert.That(derivatives[2].Subtract(new(thirdX, thirdY, 0)).Length).IsEqualTo(0).Within(1e-9);
    }

    /// <summary>Matches the native rational jet of a perspective-projected segment.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(64)]
    public async Task Should_differentiate_perspective_projected_line_through_the_requested_order(int order)
    {
        // SCX catalogue 126, projected_curve.rs::perspective_derivatives_are_the_projected_curves.
        // The managed segment has the native line's parameter interval scaled to [0, 1].
        var line = new LineSegment3d(new(0, 0, 1), new(1, 0, 2));
        var curve = new ProjectedCurve3d(line, PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default));
        var derivatives = MakeBuffer(order);

        var point = CurveEvaluation.EvaluateDerivatives(curve, .5, derivatives);
        await Assert.That(point.OffsetFrom(new(1d / 3, 0, 1)).Length).IsEqualTo(0).Within(1e-12);
        var expected = 4d / 9;
        for (var i = 0; i < order; i++)
        {
            await Assert.That(derivatives[i].Subtract(new(expected, 0, 0)).Length).IsEqualTo(0)
                .Within(1e-12 * (1 + Math.Abs(expected)));
            expected *= -(i + 2) / 1.5;
        }

        var jet = curve.EvaluateJet(.5);
        var third = jet.ThirdDerivative ?? throw new InvalidOperationException("The source jet has a third derivative.");
        await Assert.That(jet.Position.OffsetFrom(new(1d / 3, 0, 1)).Length).IsEqualTo(0).Within(1e-12);
        await Assert.That(jet.FirstDerivative.Subtract(new(4d / 9, 0, 0)).Length).IsEqualTo(0).Within(1e-12);
        await Assert.That(jet.SecondDerivative.Subtract(new(-16d / 27, 0, 0)).Length).IsEqualTo(0).Within(1e-12);
        await Assert.That(third.Subtract(new(32d / 27, 0, 0)).Length).IsEqualTo(0).Within(1e-12);
    }

    /// <summary>Compares the tilted-plane Hermite projection with differences of its projected positions.</summary>
    [Test]
    [Arguments(.2)]
    [Arguments(.5)]
    [Arguments(.8)]
    public async Task Should_match_native_perspective_Hermite_derivative_differences(double t)
    {
        // SCX catalogue 126 uses this Hermite curve and a normalized tilted plane.
        var source = new HermiteCurve3d(new(0, 0, 1), new(1, 0, 2), new(2, 1, 3), new(1, 1, 0));
        var curve = new ProjectedCurve3d(source,
            PlaneProjection3d.Perspective(new(0, 0, 6), new(.2, -.1, 1), new(.3, -2, -4)));
        const double h = 1e-4;
        var derivatives = MakeBuffer(2);

        var point = CurveEvaluation.EvaluateDerivatives(curve, t, derivatives);
        var low = CurveEvaluation.EvaluateDerivatives(curve, t - h, []).OffsetFrom(default);
        var middle = CurveEvaluation.EvaluateDerivatives(curve, t, []).OffsetFrom(default);
        var high = CurveEvaluation.EvaluateDerivatives(curve, t + h, []).OffsetFrom(default);
        var first = high.Subtract(low).Divide(2 * h);
        var second = high.Subtract(middle.Scale(2)).Add(low).Divide(h * h);
        await Assert.That(derivatives[0].Subtract(first).Length).IsEqualTo(0).Within(1e-6 * (1 + first.Length));
        await Assert.That(derivatives[1].Subtract(second).Length).IsEqualTo(0).Within(1e-4 * (1 + second.Length));

        var jet = curve.EvaluateJet(t);
        await Assert.That(jet.Position.OffsetFrom(point).Length).IsEqualTo(0).Within(1e-12);
        await Assert.That(jet.FirstDerivative.Subtract(derivatives[0]).Length).IsEqualTo(0).Within(1e-12);
        await Assert.That(jet.SecondDerivative.Subtract(derivatives[1]).Length).IsEqualTo(0).Within(1e-12);
    }

    /// <summary>Replays the pinned projection onto the rotation axis and its in-plane direction.</summary>
    [Test]
    public async Task Should_project_rotation_derivatives_through_third_order()
    {
        // Pinned curve.projected_curve golden: rotation_eval_t0.13_n3.
        var projection = PlaneProjection3d.Rotation(default, new(0, 1, 0), new(1, 0, 0));
        var curve = new ProjectedCurve3d(PinnedProjectionSpline(), projection);
        var derivatives = MakeBuffer(3);
        var position = CurveEvaluation.EvaluateDerivatives(curve, .13, derivatives);

        await Assert.That(position.OffsetFrom(new(-10.389135416666669, 5.589625000000001, 0)).Length)
            .IsEqualTo(0).Within(1e-12);
        await Assert.That(derivatives[0].Subtract(new(9.221874999999995, 12.337500000000002, 0)).Length)
            .IsEqualTo(0).Within(1e-10);
        await Assert.That(derivatives[1].Subtract(new(66.87500000000009, -202.50000000000006, 0)).Length)
            .IsEqualTo(0).Within(1e-10);
        await Assert.That(derivatives[2].Subtract(new(-62.50000000000091, 750.0000000000009, 0)).Length)
            .IsEqualTo(0).Within(1e-9);
    }

    /// <summary>Evaluates the finite perspective derivative even when projecting it as a displacement would reach the eye plane.</summary>
    [Test]
    public async Task Should_differentiate_the_projection_when_a_displaced_point_would_be_singular()
    {
        var projection = PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default);
        var source = new LineSegment3d(new(1, 2, 2), new(2, 1, 1));
        var curve = new ProjectedCurve3d(source, projection);
        var derivatives = MakeBuffer(1);
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, [])).IsEqualTo(new Point3d(1, 1, 1));
        await Assert.That(CurveEvaluation.EvaluateDerivatives(curve, .5, derivatives)).IsEqualTo(new Point3d(1, 1, 1));
        await Assert.That(derivatives[0].Subtract(new(4d / 3, 0, 0)).Length).IsEqualTo(0).Within(1e-12);
    }

    /// <summary>Preserves caller storage at the actual eye-plane singularity.</summary>
    [Test]
    public async Task Should_preserve_the_destination_when_the_perspective_curve_reaches_the_eye_plane()
    {
        var projection = PlaneProjection3d.Perspective(new(0, 0, 1), new(0, 0, 1), default);
        var curve = new ProjectedCurve3d(new LineSegment3d(new(1, 2, -1), new(1, 2, 1)), projection);
        var derivatives = MakeBuffer(3);
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, [])).Throws<ArithmeticException>();
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, derivatives)).Throws<ArithmeticException>();
        await Assert.That(derivatives.All(value => value == Sentinel)).IsTrue();
    }

    /// <summary>Leaves the managed oblique projection available through its typed evaluation.</summary>
    [Test]
    public async Task Should_refuse_oblique_projection_in_the_native_dispatcher()
    {
        var projection = PlaneProjection3d.Parallel(default, new(0, 0, 1), new(1, 0, 1));
        var source = new LineSegment3d(new(1, 2, 2), new(2, 1, 3));
        var curve = new ProjectedCurve3d(source, projection);
        await Assert.That(curve.Evaluate(.5).IsFinite).IsTrue();
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, [])).Throws<NotSupportedException>();
        var derivatives = MakeBuffer(1);
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, derivatives)).Throws<NotSupportedException>();
        await Assert.That(derivatives[0]).IsEqualTo(Sentinel);
    }

    private static async Task RefusesWithoutWriting(ICurve3d curve, int order)
    {
        var buffer = MakeBuffer(order);
        await Assert.That(() => CurveEvaluation.EvaluateDerivatives(curve, .5, buffer)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(buffer.All(value => value == Sentinel)).IsTrue();
    }

    private static HermiteCurve3d PinnedHermite() => new(default, new(1, 2, 0), new(3, 1, 0), new(1, -1, 0));

    private static BSplineCurve PinnedProjectionSpline() =>
        new(3, [new(-11, 2, -1), new(-11, 5, -.5), new(-10, 7, 0), new(-6, 4, .5),
                new(-2, 7, 1), new(2, 6, 1.5), new(4, 6, 2), new(6, 7, 2.5)],
            [0, 0, 0, 0, .2, .4, .6, .8, 1, 1, 1, 1]);

    private static OffsetCurve3d PinnedOffset() => new(new LineSegment3d(default, new(1, 0, 0)), new(0, 0, 2), .5);

    private static BSplineSurface AffinePatch(double scaleU) =>
        new(1, 1, [default, new(0, 1, 0), new(scaleU, 0, 0), new(scaleU, 1, 0)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static Vector3d[] MakeBuffer(int order)
    {
        var buffer = new Vector3d[order];
        Array.Fill(buffer, Sentinel);
        return buffer;
    }
}
