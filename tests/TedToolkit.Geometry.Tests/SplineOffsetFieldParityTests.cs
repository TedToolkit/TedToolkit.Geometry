// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts nurbs/offset_field_tests.rs and the side checks in nurbs/offset_field.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class SplineOffsetFieldParityTests
{
    [Test]
    public async Task Should_return_the_native_wing_net_and_accumulate_repeated_moves_in_order()
    {
        var wing = Wing();
        var field = wing.CreateOffsetField([new(new(3, 2), new(0, 0, 5)), new(new(2, 1), new(1, -2, .5))]);
        var edited = field.Apply(wing);
        await Assert.That(field.IsOnNet(wing)).IsTrue();
        await Assert.That(field.IsZero).IsFalse();
        await Assert.That(edited.KnotsU.SequenceEqual(wing.KnotsU)).IsTrue();
        await Assert.That(edited.KnotsV.SequenceEqual(wing.KnotsV)).IsTrue();
        await Assert.That(edited.ControlPointCountU).IsEqualTo(7);
        await Assert.That(edited.ControlPointCountV).IsEqualTo(7);
        for (var i = 0; i < 49; i++)
        {
            var offset = i switch { 23 => new Vector3d(0, 0, 5), 15 => new(1, -2, .5), _ => default };
            await Assert.That(edited.ControlPoints[i]).IsEqualTo(wing.ControlPoints[i].Along(offset, 1));
        }
        await Assert.That(wing.GetMovedSides(edited)).IsEqualTo(SurfaceBoundarySides.None);
        var repeated = wing.CreateOffsetField([new(new(1, 0), new(1, 2, 3)), new(new(1, 0), new(-1, 3, -3))]);
        await Assert.That(repeated.Vectors[7]).IsEqualTo(new Vector3d(0, 5, 0));
        var cancelled = wing.CreateOffsetField([new(new(2, 1), new(1, 2, 3)), new(new(2, 1), new(-1, -2, -3))]);
        await Assert.That(cancelled.IsZero).IsTrue();
        await Assert.That(wing.CreateOffsetField([]).IsZero).IsTrue();
    }

    [Test]
    public async Task Should_replay_the_field_after_refinement_degree_elevation_reparameterization_and_a_new_edit()
    {
        var wing = Wing();
        var locks = SurfaceOffsetLocks.All(SurfaceOffsetLock.G0);
        var field = Bump(wing, locks);
        var edited = field.Apply(wing);
        var upstream = wing.InsertKnotsU([.33, .8]).ElevateDegreeV(4);
        var replay = field.Apply(upstream);
        await Assert.That(field.IsOnNet(upstream)).IsFalse();
        await Assert.That(replay.KnotsU.SequenceEqual(upstream.KnotsU)).IsTrue();
        await Assert.That(replay.KnotsV.SequenceEqual(upstream.KnotsV)).IsTrue();
        await Assert.That(wing.GetMovedSides(replay)).IsEqualTo(SurfaceBoundarySides.None);

        var changed = wing.CreateOffsetField([new(new(4, 3), new(0, 0, 9))]).Apply(wing).Reparameterize(new(2, -1, 7, 3));
        var sum = field.Apply(changed);
        await Assert.That(field.IsOnNet(changed)).IsTrue();
        // offset_field_tests.rs::a_field_follows_the_surface_after_its_net_changes_upstream
        // evaluates the authored displacement independently on the unit box.
        // Construct its polynomial net directly so errors shared by the applications cannot cancel.
        var controls = field.Vectors.ToArray().Select(d => new Point3d(d.X, d.Y, d.Z)).ToArray();
        var fieldOnly = new BSplineSurface(field.DegreeU, field.DegreeV, controls, field.KnotsU, field.KnotsV);
        var oracleGap = 0d;
        var worst = 0d;
        for (var i = 0; i <= 10; i++)
            for (var j = 0; j <= 10; j++)
            {
                var u = i / 10d;
                var v = j / 10d;
                var a = 2 + 5 * u;
                var b = -1 + 4 * v;
                var displacement = edited.Evaluate(u, v).OffsetFrom(wing.Evaluate(u, v));
                var expected = changed.Evaluate(a, b).Along(displacement, 1);
                worst = Math.Max(worst, sum.Evaluate(a, b).OffsetFrom(expected).Length);
                worst = Math.Max(worst, replay.Evaluate(u, v).OffsetFrom(edited.Evaluate(u, v)).Length);

                var vector = fieldOnly.Evaluate(u, v).OffsetFrom(default);
                var lifted = changed.Evaluate(a, b).Along(vector, 1);
                oracleGap = Math.Max(oracleGap, sum.Evaluate(a, b).OffsetFrom(lifted).Length);
                oracleGap = Math.Max(oracleGap, replay.Evaluate(u, v).OffsetFrom(upstream.Evaluate(u, v).Along(vector, 1)).Length);
            }
        await Assert.That(worst).IsLessThan(1e-9);
        await Assert.That(oracleGap).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_compare_the_single_moving_side_at_the_midspan_of_a_repeated_knot_in_the_new_chart()
    {
        // offset_field.rs::stations and moved_sides use degree+1 stations
        // on each nonempty span. Keep every coordinate within the unit scale.
        var points = new Point3d[10];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(i / 5, (i % 5) / 4d, 0);
        var source = new BSplineSurface(1, 2, points, [0, 0, 1, 1], [0, 0, 0, .25, .25, 1, 1, 1]);
        var target = source.Reparameterize(new(2, -1, 7, 3));
        var atLimit = source.CreateOffsetField([new(new(0, 1), new(0, 0, 2e-12))]);
        var above = source.CreateOffsetField([new(new(0, 1), new(0, 0, double.BitIncrement(2e-12)))]);
        var quiet = atLimit.Apply(target);
        var moved = above.Apply(target);
        await Assert.That(atLimit.IsZero).IsFalse();
        await Assert.That(above.IsOnNet(target)).IsTrue();
        await Assert.That(moved.KnotsV.ToArray().Count(k => k == 0)).IsEqualTo(2);

        // The only displaced boundary control has basis 2s(1-s) on
        // normalized V in [0,.25]. Its peak at .125 maps to V=-.5.
        await Assert.That(quiet.Evaluate(2, -.5).Z).IsEqualTo(1e-12);
        await Assert.That(moved.Evaluate(2, -.5).Z).IsEqualTo(double.BitIncrement(1e-12));
        foreach (var v in new[] { -1d, 0, 1.5, 3 })
            await Assert.That(moved.Evaluate(2, v).Z).IsEqualTo(0d);
        await Assert.That(target.GetMovedSides(quiet)).IsEqualTo(SurfaceBoundarySides.None);
        await Assert.That(target.GetMovedSides(moved)).IsEqualTo(SurfaceBoundarySides.MinimumU);
    }

    [Test]
    public async Task Should_make_the_common_basis_in_both_axes_at_the_supports_own_knot_values()
    {
        var wing = Wing();
        var source = wing.InsertKnotU(.37, 2).ElevateDegreeU(4);
        var field = Bump(source, default);
        var target = wing.InsertKnotU(.37 + 2e-13).InsertKnotV(.67, 2).ElevateDegreeV(4);
        var sum = field.Apply(target);
        await Assert.That(sum.DegreeU).IsEqualTo(4);
        await Assert.That(sum.DegreeV).IsEqualTo(4);
        await Assert.That(sum.KnotsU.ToArray().Count(x => x == .37 + 2e-13)).IsEqualTo(3);
        await Assert.That(sum.KnotsV.ToArray().Count(x => x == .67)).IsEqualTo(3);
        var expected = field.Apply(source);
        var error = 0d;
        foreach (var u in new[] { .1, .2, .37, .7, .9 })
            foreach (var v in new[] { 0d, .5, .67, 1 })
                error = Math.Max(error, sum.Evaluate(u, v).OffsetFrom(expected.Evaluate(u, v)).Length);
        await Assert.That(error).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_preserve_the_wings_boundary_tangent_and_second_partials_at_the_locked_order()
    {
        var wing = Wing();
        var inner = Bump(wing, SurfaceOffsetLocks.All(SurfaceOffsetLock.G2)).Apply(wing);
        await Assert.That(inner.Evaluate(.5, .5).OffsetFrom(wing.Evaluate(.5, .5)).Length).IsGreaterThan(1);
        await Assert.That(wing.GetMovedSides(inner)).IsEqualTo(SurfaceBoundarySides.None);
        var worst = 0d;
        for (var i = 0; i <= 20; i++)
        {
            var t = i / 20d;
            foreach (var (u, v) in new[] { (0d, t), (1d, t), (t, 0d), (t, 1d) })
            {
                var original = new Vector3d[8];
                var actual = new Vector3d[8];
                var a = wing.EvaluateDerivatives(u, v, 2, 2, original);
                var b = inner.EvaluateDerivatives(u, v, 2, 2, actual);
                worst = Math.Max(worst, a.OffsetFrom(b).Length / (1 + a.OffsetFrom(default).Length));
                for (var k = 0; k < 8; k++)
                    worst = Math.Max(worst, actual[k].Subtract(original[k]).Length / (1 + original[k].Length));
            }
        }
        await Assert.That(worst).IsLessThan(1e-9);
    }

    [Test]
    [Arguments(SurfaceOffsetLock.G0, 0)]
    [Arguments(SurfaceOffsetLock.G1, 1)]
    public async Task Should_hold_only_the_requested_cross_order_on_one_side(SurfaceOffsetLock level, int order)
    {
        var wing = Wing();
        var edited = Bump(wing, new(MinimumU: level)).Apply(wing);
        var largestNext = 0d;
        for (var i = 0; i <= 20; i++)
        {
            var before = new Vector3d[2];
            var after = new Vector3d[2];
            var a = wing.EvaluateDerivatives(0, i / 20d, 2, 0, before);
            var b = edited.EvaluateDerivatives(0, i / 20d, 2, 0, after);
            await Assert.That(b.OffsetFrom(a).Length).IsLessThan(1e-9 * (1 + a.OffsetFrom(default).Length));
            if (order == 1)
                await Assert.That(after[0].Subtract(before[0]).Length).IsLessThan(1e-9 * (1 + before[0].Length));
            largestNext = Math.Max(largestNext, after[order].Subtract(before[order]).Length);
        }
        await Assert.That(largestNext).IsGreaterThan(1e-6);
    }

    [Test]
    public async Task Should_refuse_a_locked_selection_invalid_point_and_malformed_field()
    {
        var wing = Wing();
        var locks = SurfaceOffsetLocks.All(SurfaceOffsetLock.G1);
        SurfaceControlPointIndex[] held = [new(0, 2), new(1, 2), new(6, 2), new(5, 2),
            new(3, 0), new(3, 1), new(3, 6), new(3, 5)];
        foreach (var index in held)
            await Assert.That(() => wing.CreateOffsetField([new(index, new(0, 0, 1))], locks)).Throws<ArgumentException>();
        await Assert.That(() => wing.CreateOffsetField([new(new(0, 0), default)], locks)).Throws<ArgumentException>();
        await Assert.That(() => wing.CreateOffsetField([new(new(7, 0), new(0, 0, 1))])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => wing.CreateOffsetField([new(new(3, 2), new(double.NaN, 0, 0))])).Throws<ArgumentException>();
        await Assert.That(() => wing.CreateOffsetField([], new((SurfaceOffsetLock)9))).Throws<ArgumentOutOfRangeException>();
        var field = wing.CreateOffsetField([new(new(3, 3), new(0, 0, 1))], locks);
        await Assert.That(() => new SplineOffsetField(3, 3, field.KnotsU[..^1], field.KnotsV, field.Vectors))
            .Throws<ArgumentException>();
        await Assert.That(() => wing.GetMovedSides(wing.Reparameterize(new(-1, -1, 1, 1)))).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_move_the_weighted_quarter_tube_rim_and_keep_the_base_at_its_station()
    {
        var weight = Math.Sqrt(.5);
        double[] weights = [1, 1, weight, weight, 1, 1];
        var tube = new BSplineSurface(2, 1,
            [new(10, 0, 0), new(10, 0, 20), new(10, 10, 0), new(10, 10, 20), new(0, 10, 0), new(0, 10, 20)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], weights);
        var field = tube.CreateOffsetField([new(new(0, 1), new(5, 0, 0)), new(new(1, 1), new(5, 5, 0)),
            new(new(2, 1), new(0, 5, 0))], new(MinimumV: SurfaceOffsetLock.G0));
        var edited = field.Apply(tube);
        await Assert.That(edited.Weights.SequenceEqual(weights)).IsTrue();
        await Assert.That(tube.GetMovedSides(edited)).IsEqualTo(SurfaceBoundarySides.MinimumU |
            SurfaceBoundarySides.MaximumU | SurfaceBoundarySides.MaximumV);
        for (var i = 0; i <= 20; i++)
        {
            var u = i / 20d;
            var bottom = edited.Evaluate(u, 0);
            var top = edited.Evaluate(u, 1);
            var previous = tube.Evaluate(u, 1);
            await Assert.That(bottom.X * bottom.X + bottom.Y * bottom.Y).IsEqualTo(100d).Within(1e-10);
            await Assert.That(bottom.Z).IsEqualTo(0d).Within(1e-12);
            await Assert.That(top.X * top.X + top.Y * top.Y).IsEqualTo(225d).Within(1e-10);
            await Assert.That(top.Z).IsEqualTo(20d).Within(1e-12);
            await Assert.That(top.X).IsEqualTo(1.5 * previous.X).Within(1e-12);
            await Assert.That(top.Y).IsEqualTo(1.5 * previous.Y).Within(1e-12);
        }
        var resized = tube.Reparameterize(new(2, -1, 7, 3));
        await Assert.That(field.IsOnNet(resized)).IsTrue();
        await Assert.That(field.Apply(resized).Weights.SequenceEqual(weights)).IsTrue();
        var refined = tube.InsertKnotU(.6);
        await Assert.That(field.IsOnNet(refined)).IsFalse();
        await Assert.That(() => field.Apply(refined)).Throws<ArgumentException>();
        var unitWeights = WeightedWing();
        await Assert.That(() => Wing().CreateOffsetField([]).Apply(unitWeights.InsertKnotU(.6))).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_reject_a_weighted_net_with_the_same_size_but_a_different_normalized_knot()
    {
        var support = WeightedWing();
        var field = support.CreateOffsetField([new(new(3, 3), new(0, 0, 1))]);
        var knots = support.KnotsU.ToArray();
        knots[5] += 5e-13;
        var nearby = new BSplineSurface(3, 3, support.ControlPoints, knots, support.KnotsV, support.Weights);
        await Assert.That(field.IsOnNet(nearby)).IsTrue();
        await Assert.That(field.Apply(nearby).KnotsU[5]).IsEqualTo(knots[5]);
        knots[5] += 2e-12;
        var shifted = new BSplineSurface(3, 3, support.ControlPoints, knots, support.KnotsV, support.Weights);
        await Assert.That(field.IsOnNet(shifted)).IsFalse();
        await Assert.That(() => field.Apply(shifted)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_compare_curves_even_when_an_unclamped_end_row_did_not_move()
    {
        var points = new Point3d[10];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(i / 2, i % 2, 0);
        var source = BSplineSurface.CreateUnclamped(2, 1, points, [-2, -1, 0, 1, 2, 3, 4, 5], [0, 0, 1, 1]);
        var field = source.CreateOffsetField([new(new(1, 0), new(0, 0, 1))], new(MinimumU: SurfaceOffsetLock.G0));
        var edited = field.Apply(source);
        await Assert.That(edited.ControlPoints[0]).IsEqualTo(source.ControlPoints[0]);
        await Assert.That(edited.Evaluate(0, 0).Z).IsEqualTo(.5).Within(1e-12);
        await Assert.That(source.GetMovedSides(edited)).IsEqualTo(SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MinimumV);

        var sheet = Wing().Reparameterize(new(-2, -3, 1, 4));
        var scaled = new BSplineSurface(3, 3, sheet.ControlPoints.ToArray().Select(p => p with { X = p.X + 1e9 }).ToArray(),
            sheet.KnotsU, sheet.KnotsV);
        var quiet = scaled.CreateOffsetField([new(new(0, 0), new(0, 0, 1e-5))]).Apply(scaled);
        await Assert.That(scaled.GetMovedSides(quiet)).IsEqualTo(SurfaceBoundarySides.None);
    }

    [Test]
    public async Task Should_replay_an_open_net_across_a_changed_chart_without_losing_exterior_knots()
    {
        var support = OpenPanel();
        var field = support.CreateOffsetField([new(new(1, 0), new(0, 0, 3))],
            new(MinimumU: SurfaceOffsetLock.G0, MaximumU: SurfaceOffsetLock.G2, MaximumV: SurfaceOffsetLock.G0));
        await Assert.That(field.KnotsU[2]).IsEqualTo(2d / 7);
        await Assert.That(field.KnotsU[^3]).IsEqualTo(5d / 7);
        var retimed = support.Reparameterize(new(10, 20, 16, 26));
        await Assert.That(field.IsOnNet(retimed)).IsTrue();
        var changed = retimed.InsertKnotU(13).ElevateDegreeV(3);
        var edited = field.Apply(changed);
        await Assert.That(edited.KnotsU.SequenceEqual(changed.KnotsU)).IsTrue();
        await Assert.That(edited.KnotsV.SequenceEqual(changed.KnotsV)).IsTrue();
        await Assert.That(edited.Evaluate(10, 20).Z).IsEqualTo(1.5).Within(1e-12);
        await Assert.That(edited.Evaluate(10, 23).Z).IsEqualTo(.75).Within(1e-12);
        await Assert.That(changed.GetMovedSides(edited)).IsEqualTo(SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MinimumV);

        // G2 holds three rows at the far end. G0 holds the last column, even for a zero selection.
        await Assert.That(() => support.CreateOffsetField([new(new(2, 0), new(0, 0, 1))],
            new(MaximumU: SurfaceOffsetLock.G2))).Throws<ArgumentException>();
        await Assert.That(() => support.CreateOffsetField([new(new(1, 1), default)],
            new(MaximumV: SurfaceOffsetLock.G0))).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_keep_unclamped_weights_on_replay_and_compare_all_exterior_knots()
    {
        double[] weights = [1, 1, 2, 1, 1, 1, 1, 1, 1, 1];
        var source = OpenPanel(weights);
        var retimed = source.Reparameterize(new(10, 20, 16, 26));
        var field = source.CreateOffsetField([new(new(1, 0), new(0, 0, 3))]);
        var edited = field.Apply(retimed);
        await Assert.That(edited.Weights.SequenceEqual(weights)).IsTrue();
        await Assert.That(edited.Evaluate(10, 20).Z).IsEqualTo(2d).Within(1e-12);
        await Assert.That(retimed.GetMovedSides(edited)).IsEqualTo(SurfaceBoundarySides.MinimumU | SurfaceBoundarySides.MinimumV);

        var exterior = retimed.KnotsU.ToArray();
        exterior[1] += .25;
        var different = BSplineSurface.CreateUnclamped(2, 1, retimed.ControlPoints, exterior, retimed.KnotsV, weights);
        await Assert.That(retimed.ActiveSurfaceBounds).IsEqualTo(different.ActiveSurfaceBounds);
        await Assert.That(field.IsOnNet(different)).IsFalse();
        await Assert.That(() => field.Apply(different)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_reject_elevation_on_an_open_axis_even_if_clamping_would_produce_a_matching_domain()
    {
        var open = OpenPanel();
        var clamped = Wing();
        await Assert.That(() => open.CreateOffsetField([]).Apply(clamped)).Throws<ArgumentException>();
        await Assert.That(() => clamped.CreateOffsetField([]).Apply(open)).Throws<ArgumentException>();
        var high = clamped.ElevateDegreeU(18);
        await Assert.That(() => high.CreateOffsetField([]).Apply(clamped)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_sample_the_final_station_even_when_it_rounds_beyond_the_active_box()
    {
        var wing = Wing().Extract(new(0, 0, .2, .3)).Reparameterize(new(0, 0, .1, .1));
        var moved = wing.CreateOffsetField([new(new(3, 3), new(0, 0, 1))]).Apply(wing);
        await Assert.That(wing.GetMovedSides(moved)).IsEqualTo(SurfaceBoundarySides.MaximumU | SurfaceBoundarySides.MaximumV);

        // The full box agrees. The first support must continue its end spans to
        // the second one's active limits on the same full knots.
        var source = OpenPanel();
        var lifted = new BSplineSurface(2, 1, source.ControlPoints.ToArray().Select(p => p with { Z = 1 }).ToArray(),
            [-2, -2, -2, 1, 2, 5, 5, 5], source.KnotsV);
        await Assert.That(source.GetMovedSides(lifted)).IsEqualTo(SurfaceBoundarySides.All);
    }

    [Test]
    public async Task Should_skip_the_negligible_first_exterior_span_at_the_low_station()
    {
        var source = BSplineSurface.CreateUnclamped(1, 1,
            [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(2, 0, 0), new(2, 1, 0)],
            [-1, 0, 4e-13, 1, 2], [0, 0, 1, 1]);
        var edited = source.CreateOffsetField([new(new(0, 0), new(0, 0, 1))]).Apply(source);
        await Assert.That(edited.ControlPoints[0].Z).IsEqualTo(1d);
        await Assert.That(source.GetMovedSides(edited)).IsEqualTo(SurfaceBoundarySides.None);
    }

    private static BSplineSurface OpenPanel(double[]? weights = null)
    {
        var points = new Point3d[10];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(i / 2, i % 2, 0);
        return BSplineSurface.CreateUnclamped(2, 1, points, [-2, -1, 0, 1, 2, 3, 4, 5], [0, 0, 1, 1], weights ?? []);
    }

    private static BSplineSurface WeightedWing()
    {
        var wing = Wing();
        return new(3, 3, wing.ControlPoints, wing.KnotsU, wing.KnotsV, Enumerable.Repeat(1d, 49).ToArray());
    }

    private static SplineOffsetField Bump(BSplineSurface surface, SurfaceOffsetLocks locks)
    {
        var moves = new List<SurfaceControlPointOffset>();
        for (var i = 0; i < surface.ControlPointCountU; i++)
            for (var j = 0; j < surface.ControlPointCountV; j++)
            {
                if (i < (int)locks.MinimumU || surface.ControlPointCountU - i <= (int)locks.MaximumU ||
                    j < (int)locks.MinimumV || surface.ControlPointCountV - j <= (int)locks.MaximumV)
                    continue;
                var k = (i * 7 + j * 3) % 5;
                moves.Add(new(new(i, j), new(.4 * k, -.3, 6 - k)));
            }
        return surface.CreateOffsetField(moves.ToArray(), locks);
    }

    private static BSplineSurface Wing()
    {
        var net = new Point3d[49];
        for (var i = 0; i < 7; i++)
            for (var j = 0; j < 7; j++)
            {
                var chord = i / 6d;
                var span = j / 6d;
                var scale = 1 - .45 * span;
                var camber = .12 * Math.Sin(Math.PI * chord) * scale;
                var twist = .08 * span * (chord - .3);
                net[i * 7 + j] = new(100 * chord * scale + 20 * span, 300 * span, 100 * (camber + twist));
            }
        return new(3, 3, net, [0, 0, 0, 0, .2, .45, .7, 1, 1, 1, 1], [0, 0, 0, 0, .3, .5, .8, 1, 1, 1, 1]);
    }
}
