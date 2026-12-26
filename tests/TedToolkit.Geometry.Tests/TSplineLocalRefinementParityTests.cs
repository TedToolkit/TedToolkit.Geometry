// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-nurbs/src/tspline/tests.rs::{a_cut_across_the_domain_is_boehm_knot_insertion,
// local_refinement_keeps_the_surface,analysis_suitability_follows_t_junction_extensions,
// hostile_tspline_input_is_refused}.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineLocalRefinementParityTests
{
    [Test]
    public async Task Should_match_tensor_knot_insertion_across_the_zero_width_clamped_frame()
    {
        var tensor = Net(4);
        var cage = TSplineSurface3d.FromTensor(tensor);
        var refined = cage.Refine([new(true, .33, 0, 1), new(false, .75, 0, 1)]);
        await Assert.That(refined.IsRegular).IsTrue();
        var expected = tensor.InsertKnotU(.33).InsertKnotV(.75);
        var actual = refined.ToTensor();
        await Assert.That(actual.KnotsU.SequenceEqual(expected.KnotsU)).IsTrue();
        await Assert.That(actual.KnotsV.SequenceEqual(expected.KnotsV)).IsTrue();
        await Assert.That(actual.ControlPoints.Length).IsEqualTo(expected.ControlPoints.Length);
        var worst = 0d;
        for (var i = 0; i < actual.ControlPoints.Length; i++)
        {
            var a = actual.ControlPoints[i].OffsetFrom(default).Scale(actual.Weights[i]);
            var b = expected.ControlPoints[i].OffsetFrom(default).Scale(expected.Weights[i]);
            worst = Math.Max(worst, a.Subtract(b).Length + Math.Abs(actual.Weights[i] - expected.Weights[i]));
        }
        await Assert.That(worst).IsLessThan(1e-12);
        await SameShape(cage, refined);
    }

    [Test]
    public async Task Should_keep_one_cut_local_and_resolve_the_crossing_when_a_second_cut_meets_its_end()
    {
        var cage = TSplineSurface3d.FromTensor(Net(7));
        var shortLine = cage.Refine([new(true, .33, .3, .6)]);
        await Assert.That(shortLine.IsRegular).IsFalse();
        await Assert.That(shortLine.ControlPoints.Length).IsEqualTo(cage.ControlPoints.Length + 2);
        await Assert.That(shortLine.IsAnalysisSuitable).IsTrue();
        await SameShape(cage, shortLine);

        // U=.33 has been authored only on the one strip. The two new
        // directions meet its extensions and require a horizontal repair.
        var refined = shortLine.Refine([new(false, .45, .2, .45), new(true, .39, .3, .45)]);
        await Assert.That(refined.IsAnalysisSuitable).IsTrue();
        await Assert.That(refined.IsRegular).IsFalse();
        await Assert.That(refined.ControlPoints.Length).IsGreaterThan(shortLine.ControlPoints.Length);
        await SameShape(cage, refined);
        var worst = 0d;
        for (var i = 0; i <= 50; i++)
            for (var j = 0; j <= 50; j++)
            {
                var sum = 0d;
                for (var k = 0; k < refined.ControlPoints.Length; k++)
                    sum += refined.EvaluateBlendingFunction(k, i / 50d, j / 50d);
                worst = Math.Max(worst, Math.Abs(sum - 1));
            }
        await Assert.That(worst).IsLessThan(1e-14);
    }

    [Test]
    public async Task Should_close_records_against_a_rational_short_row_while_leaving_the_remote_frame_unmodified()
    {
        var cage = ShortRow(7, 3, false);
        await Assert.That(cage.IsAnalysisSuitable).IsTrue();
        var refined = cage.Refine([new(true, 2.5, 2, 4), new(false, 3.5, 3, 5)]);
        await Assert.That(refined.IsAnalysisSuitable).IsTrue();
        await Assert.That(refined.IsRegular).IsFalse();
        await Assert.That(refined.ControlPoints.Length).IsEqualTo(56);
        await Assert.That(refined.Weights[0]).IsEqualTo(cage.Weights[0]);
        await SameShape(cage, refined);
    }

    [Test]
    public async Task Should_preserve_the_chart_without_repairing_an_unrelated_cross_on_an_unsuitable_input()
    {
        var cage = ShortRow(9, 4, true);
        await Assert.That(cage.IsAnalysisSuitable).IsFalse();
        var refined = cage.Refine([new(true, 2.5, 2, 3)]);
        await Assert.That(refined.IsAnalysisSuitable).IsFalse();
        await SameShape(cage, refined);
    }

    [Test]
    public async Task Should_extend_an_existing_run_once_and_leave_the_original_unchanged_on_cancellation_or_refusal()
    {
        var cage = ShortRow(7, 3, false);
        TSplineCut[] cuts = [new(true, 2.5, 1, 5)];
        var once = cage.Refine(cuts);
        var twice = once.Refine(cuts);
        await Assert.That(once.KnotsU.SequenceEqual(twice.KnotsU)).IsTrue();
        await Assert.That(once.Runs.SequenceEqual(twice.Runs)).IsTrue();
        await Assert.That(once.ControlPoints.SequenceEqual(twice.ControlPoints)).IsTrue();
        await Assert.That(once.Weights.SequenceEqual(twice.Weights)).IsTrue();
        await Assert.That(cage.Refine([new(false, 3, 3, 6)]).IsRegular).IsTrue();

        TSplineCut[] refused =
        [
            new(true, double.NaN, 1, 2), new(true, 2.5, 2, 1), new(true, 2.5, 1, double.PositiveInfinity),
            new(true, .5, 1, 2), new(false, 5, 1, 2), new(false, 9, 1, 2), new(true, 2.5, 8, 9),
        ];
        foreach (var cut in refused)
            await Assert.That(() => cage.Refine([cut])).Throws<ArgumentException>();
        await Assert.That(() => cage.Refine(cuts, new(true))).Throws<OperationCanceledException>();
        await Assert.That(cage.ControlPoints.Length).IsEqualTo(46);
        await Assert.That(cage.KnotsU.Length).IsEqualTo(7);
    }

    [Test]
    public async Task Should_refuse_ambiguous_stations_and_enforce_the_cut_and_line_limits_before_growth()
    {
        var cage = TSplineSurface3d.CreateFlat(10, 10, 1, 1, 1);
        var repeated = TSplineSurface3d.FromTensor(BSplineSurface.FromControlNet(1, 1, new Point3d[8],
            [0, 0, 1, 1, 2, 2], [0, 0, 1, 1]));
        await Assert.That(() => repeated.Refine([new(true, 1, 0, 1)])).Throws<NotSupportedException>();

        var allowed = Enumerable.Repeat(new TSplineCut(true, .5, 0, 1), 4096).ToArray();
        await Assert.That(cage.Refine(allowed).ControlPoints.Length).IsEqualTo(6);
        await Assert.That(() => cage.Refine(Enumerable.Repeat(allowed[0], 5000).ToArray())).Throws<NotSupportedException>();
        var many = Enumerable.Range(1, 4095).Select(i => new TSplineCut(false, i / 4096d, 0, 1)).ToArray();
        await Assert.That(() => cage.Refine(many)).Throws<NotSupportedException>();
    }

    // solidcore-nurbs/src/tspline/tests.rs::bezier_extraction_reproduces_the_surface.
    // This uses the pin's two distinct LCG draw orders for the mesh and tensor.
    [Test]
    public async Task Should_tile_the_original_chart_and_match_the_weighted_junction_tensor_and_two_cut_cage()
    {
        var net = ShortRow(7, 5, false);
        var tensor = TSplineSurface3d.FromTensor(Net(8));
        await CheckElements(net);
        var elements = tensor.GetBezierElements();
        await Assert.That(elements.Count).IsEqualTo(15);
        await CheckElements(tensor);
        var local = tensor.Refine([new(true, .33, .3, .6), new(false, .45, .2, .45)]);
        await CheckElements(local);
        await Assert.That(() => net.GetBezierElements(new(true))).Throws<OperationCanceledException>();
    }

    private static async Task CheckElements(TSplineSurface3d source)
    {
        var area = 0d;
        var worst = 0d;
        foreach (var (chart, patch) in source.GetBezierElements())
        {
            area += chart.U.Length * chart.V.Length;
            for (var i = 0; i <= 6; i++)
                for (var j = 0; j <= 6; j++)
                {
                    var u = chart.Min.X + chart.U.Length * i / 6;
                    var v = chart.Min.Y + chart.V.Length * j / 6;
                    var point = patch.Evaluate(i / 6d, j / 6d);
                    worst = Math.Max(worst, point.OffsetFrom(source.Evaluate(u, v)).Length);
                }
        }
        var bounds = source.ActiveSurfaceBounds;
        await Assert.That(Math.Abs(area - bounds.U.Length * bounds.V.Length)).IsLessThan(1e-12);
        await Assert.That(worst).IsLessThan(1e-12);
    }

    private static TSplineSurface3d ShortRow(int n, ulong seed, bool crossing)
    {
        var runs = new TSplineRun[2 * n];
        for (var i = 0; i < n; i++)
        {
            runs[i] = new(true, i, 0, crossing && i == 5 ? 3 : n - 1);
            runs[n + i] = new(false, i, 0, i == n / 2 ? n / 2 : n - 1);
        }
        var lines = Enumerable.Range(0, n).Select(i => (double)i).ToArray();
        var points = new Point3d[crossing ? 73 : 46];
        var weights = new double[points.Length];
        for (var k = 0; k < points.Length; k++)
            points[k] = new(10 * Unit(ref seed), 10 * Unit(ref seed), 10 * Unit(ref seed));
        for (var k = 0; k < points.Length; k++)
            weights[k] = .5 + Unit(ref seed);
        return new(3, 3, lines, lines, runs, points, weights);
    }

    private static BSplineSurface Net(ulong seed)
    {
        var points = new Point3d[48];
        var weights = new double[48];
        for (var j = 0; j < 6; j++)
            for (var i = 0; i < 8; i++)
            {
                var at = i * 6 + j;
                points[at] = new(10 * Unit(ref seed), 10 * Unit(ref seed), 10 * Unit(ref seed));
                weights[at] = .5 + Unit(ref seed);
            }
        return new(3, 3, points, [0, 0, 0, 0, .2, .45, .5, .8, 1, 1, 1, 1], [0, 0, 0, 0, .3, .6, 1, 1, 1, 1], weights);
    }

    private static double Unit(ref ulong seed)
    {
        seed = unchecked(seed * 6364136223846793005UL + 1442695040888963407UL);
        return (seed >> 11) / 9007199254740992d;
    }

    private static async Task SameShape(TSplineSurface3d original, TSplineSurface3d refined)
    {
        var box = original.ActiveSurfaceBounds;
        await Assert.That(refined.ActiveSurfaceBounds).IsEqualTo(box);
        var worst = 0d;
        for (var i = 0; i <= 60; i++)
            for (var j = 0; j <= 60; j++)
            {
                var u = box.Min.X + box.U.Length * i / 60;
                var v = box.Min.Y + box.V.Length * j / 60;
                worst = Math.Max(worst, original.Evaluate(u, v).OffsetFrom(refined.Evaluate(u, v)).Length);
            }
        await Assert.That(worst).IsLessThan(1e-12);
    }
}
