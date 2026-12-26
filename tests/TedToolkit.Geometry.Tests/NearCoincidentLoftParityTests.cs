namespace TedToolkit.Geometry.Tests;

internal sealed class NearCoincidentLoftParityTests
{
    // bspline_coincide.rs::densely_knotted_sheets_apart_at_a_probe_are_not_whole_identity.
    // The first probe is exactly on row 150. Every corner agrees and the hulls overlap.
    [Test]
    public async Task Should_exclude_each_full_chart_of_the_native_zigzag_at_a_continuous_knot()
    {
        var flat = Sheet(_ => 0);
        var zigzag = Sheet(i => i is 0 or 300 ? 0 : i % 2 == 0 ? 1 : -1);
        await Assert.That(zigzag.Evaluate(.5, .5).Z).IsEqualTo(1d);
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(flat);
        var b = SurfaceIntersections.PrepareSplineIntersectionPatch(zigzag);
        var proof = SurfaceIntersections.CertifyPreparedExactCoincidence(a, b, out var mismatches);
        await Assert.That(proof.HasValue).IsFalse();
        await Assert.That(mismatches).IsEqualTo(8);
        await Assert.That(SurfaceIntersections.CertifyBooleanCommonGrid(flat, zigzag).Map.HasValue).IsFalse();
        await Assert.That(SurfaceIntersections.CertifyBooleanCommonGrid(flat, flat).Map.HasValue).IsTrue();
    }

    [Test]
    public async Task Should_keep_the_exact_grid_when_the_probes_miss_a_local_difference()
    {
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(Sheet(_ => 0));
        var b = SurfaceIntersections.PrepareSplineIntersectionPatch(Sheet(i => i == 20 ? 1e-9 : 0));
        var proof = SurfaceIntersections.CertifyPreparedExactCoincidence(a, b, out var mismatches);
        await Assert.That(proof.HasValue).IsFalse();
        await Assert.That(mismatches).IsEqualTo(7);
    }

    [Test]
    public async Task Should_trace_all_four_sides_of_the_same_dense_sheet_after_axis_exchange()
    {
        var sheet = Sheet(_ => 0);
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(sheet);
        var b = SurfaceIntersections.PrepareSplineIntersectionPatch(sheet.SwapUV());
        var proof = SurfaceIntersections.CertifyPreparedExactCoincidence(a, b, out var mismatches);
        await Assert.That(proof.HasValue).IsTrue();
        await Assert.That(proof.GetValueOrDefault().Map.Swap).IsTrue();
        await Assert.That(mismatches).IsEqualTo(4);
        await Assert.That(SurfaceIntersections.TryIntersectSplineTraces(a, b, 1e-7, out var result)).IsTrue();
        var curves = result!.Curves.ToArray();
        await Assert.That(curves.Length).IsEqualTo(4);
        await Assert.That(curves.All(curve => curve.IsCoincidentBoundary)).IsTrue();
    }

    // The native near_identical_many_span_sheets_stop_at_the_first_unequal_cell controls.
    [Test]
    [Arguments(40, 0)]
    [Arguments(400, 8)]
    public async Task Should_refuse_a_sub_tolerance_difference_between_two_fitted_lofts(int spans, int expectedRejections)
    {
        var a = SurfaceIntersections.PrepareSplineIntersectionPatch(Loft(0));
        var b = SurfaceIntersections.PrepareSplineIntersectionPatch(Loft(1e-9));
        var proof = SurfaceIntersections.CertifyPreparedExactCoincidence(a, b, out var mismatches);
        await Assert.That(proof.HasValue).IsFalse();
        await Assert.That(mismatches).IsEqualTo(expectedRejections);

        BSplineSurface Loft(double epsilon)
        {
            var points = new Point3d[(spans + 3) * 7];
            for (var i = 0; i < spans + 3; i++)
            for (var j = 0; j < 7; j++)
            {
                var x = (double)i;
                var y = (double)j;
                var z = .3 * x - .004 * x * x + .1 * y * y;
                points[i * 7 + j] = new(x, y, z + epsilon * (1 + x + y) / 3);
            }
            return new(3, 3, points, Clamped(spans), Clamped(4));
        }

        static double[] Clamped(int count) => new[] { 0d, 0d, 0d, 0d }
            .Concat(Enumerable.Range(1, count - 1).Select(i => i / (double)count)).Concat([1d, 1d, 1d, 1d]).ToArray();
    }

    /// <summary>The first disagreement lies at a continuous knot missed by all strict interior witnesses.</summary>
    [Test]
    public async Task Should_reject_a_dense_boolean_chart_at_the_native_midpoint_before_exact_decomposition()
    {
        var flat = Sheet(_ => 0);
        var local = Sheet(row => row == 150 ? 1 : 0);
        var proof = SurfaceIntersections.CertifyBooleanCommonGrid(flat, local, singleMap: default(SurfaceIntersections.BooleanSplineAffineMap));
        await Assert.That(proof.Map.HasValue).IsFalse();
        await Assert.That(proof.RawPointRejections).IsEqualTo(0);
        await Assert.That(proof.ChartProbeRejections).IsEqualTo(1);
        await Assert.That(proof.WorkSpent).IsEqualTo(0);

        var missed = SurfaceIntersections.CertifyBooleanCommonGrid(flat, Sheet(row => row == 20 ? 1e-9 : 0),
            singleMap: default(SurfaceIntersections.BooleanSplineAffineMap));
        await Assert.That(missed.Map.HasValue).IsFalse();
        await Assert.That(missed.ChartProbeRejections).IsEqualTo(0);
        await Assert.That(missed.RestrictionWork).IsGreaterThan(0);
    }

    private static BSplineSurface Sheet(Func<int, double> height)
    {
        var points = new Point3d[301 * 2];
        var knots = new double[303];
        for (var i = 0; i <= 300; i++)
        {
            var x = i / 300d;
            knots[i + 1] = x;
            points[2 * i] = new(x, 0, height(i));
            points[2 * i + 1] = new(x, 1, height(i));
        }
        knots[^1] = 1;
        return new(1, 1, points, knots, [0, 0, 1, 1]);
    }
}
