namespace TedToolkit.Geometry.Tests;

internal sealed class CompactCommonGridMismatchTests
{
    private static readonly SurfaceIntersections.BooleanSplineAffineMap Identity = new(false, false, false);

    // solidcore-kernel/src/surface/bspline_coincide.rs::fp_map_has_point_mismatch (#31553).
    // The first cell agrees, so the all-cells-apart filter cannot exclude this map.
    // With 203 + 11 knots, the first four strict raw probes hit knots and the
    // non-dyadic one is clear of the defect. Only the last chart probe sees it.
    [Test]
    public async Task Should_find_the_fourth_knot_probe_before_charging_the_compact_boolean_grid()
    {
        var flat = Sheet(-1);
        var raised = Sheet(75);
        await Assert.That(raised.Evaluate(.375, .125).Z).IsEqualTo(1d);
        var proof = SurfaceIntersections.CertifyBooleanCommonGrid(flat, raised, singleMap: Identity);
        await Assert.That(proof.Map.HasValue).IsFalse();
        await Assert.That(proof.CornerRejections).IsEqualTo(0);
        await Assert.That(proof.RawPointRejections).IsEqualTo(0);
        await Assert.That(proof.ChartProbeRejections).IsEqualTo(1);
        await Assert.That(proof.WorkSpent).IsEqualTo(0);

        var exact = SurfaceIntersections.CertifyBooleanCommonGrid(flat, raised, singleMap: Identity, useRawWitness: false);
        await Assert.That(exact.Map.HasValue).IsFalse();
        await Assert.That(exact.ChartProbeRejections).IsEqualTo(0);
        await Assert.That(exact.DecompositionWork).IsEqualTo(3200);
        await Assert.That(exact.RestrictionWork).IsEqualTo(74 * 8 + 1);
    }

    [Test]
    public async Task Should_spend_the_shared_budget_when_all_chart_stations_agree()
    {
        var flat = Sheet(-1);
        var missed = SurfaceIntersections.CertifyBooleanCommonGrid(flat, Sheet(78), singleMap: Identity);
        await Assert.That(missed.Map.HasValue).IsFalse();
        await Assert.That(missed.RawPointRejections).IsEqualTo(0);
        await Assert.That(missed.ChartProbeRejections).IsEqualTo(0);
        await Assert.That(missed.DecompositionWork).IsEqualTo(3200);
        await Assert.That(missed.RestrictionWork).IsEqualTo(77 * 8 + 1);

        var shortfall = SurfaceIntersections.CertifyBooleanCommonGrid(flat, flat, workLimit: 4799, singleMap: Identity);
        await Assert.That(shortfall.Map.HasValue).IsFalse();
        await Assert.That(shortfall.WorkSpent).IsEqualTo(4799);
        var complete = SurfaceIntersections.CertifyBooleanCommonGrid(flat, flat, workLimit: 4800, singleMap: Identity);
        await Assert.That(complete.Map.HasValue).IsTrue();
        await Assert.That(complete.RestrictionWork).IsEqualTo(1600);
    }

    private static BSplineSurface Sheet(int row)
    {
        var points = new Point3d[201 * 9];
        for (var i = 0; i <= 200; i++)
            for (var j = 0; j <= 8; j++)
                points[i * 9 + j] = new(i / 200d, j / 8d, i == row && j == 1 ? 1 : 0);
        return new(1, 1, points, Knots(200), Knots(8));

        static double[] Knots(int count) => [0, .. Enumerable.Range(0, count + 1).Select(i => i / (double)count), 1];
    }
}
