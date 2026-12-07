// Adapts the control-net regressions in SolidCore's solidcore-step/src/topology_tests.rs.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class ControlNetRepairTests
{
    private const double Tolerance = .001;

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_repair_the_short_reversal_in_either_control_direction(bool transpose)
    {
        var authored = new BSplineSurface(1, 3,
            [default, new(4, 0, 0), new(4, 0, 0), new(7, 0, 0), new(10, 0, 0),
                new(0, 5, 0), new(4, 5, 0), new(3.9995, 5, 0), new(7, 5, 0), new(10, 5, 0)],
            [0, 0, 1, 1], [0, 0, 0, 0, .5, 1, 1, 1, 1]);
        if (transpose)
            authored = authored.SwapUV();
        var repaired = SplineControlRepair.Unfold(authored, Tolerance);
        var comparison = transpose ? repaired.SwapUV() : repaired;
        await Assert.That(comparison.ControlPoints[7]).IsEqualTo(new Point3d(4, 5, 0));
        await Assert.That(ReferenceEquals(SplineControlRepair.Unfold(repaired, Tolerance), repaired)).IsTrue();
        var worst = 0d;
        for (var u = 0; u <= 20; u++)
        for (var v = 0; v <= 20; v++)
            worst = Math.Max(worst, repaired.Evaluate(u / 20d, v / 20d).OffsetFrom(authored.Evaluate(u / 20d, v / 20d)).Length);
        await Assert.That(worst).IsLessThanOrEqualTo(.0005 + 1e-14);
    }

    [Test]
    public async Task Should_bound_both_passes_against_the_unmodified_net()
    {
        double[] knots = [0, 0, 0, 1, 1, 1];
        var authored = new BSplineSurface(2, 2,
            [new(0, -1, 0), new(3.9988, 0, 0), new(5, -1, 0), default, new(4, 0, 0), new(3.9994, 0, 0),
                new(0, 1, 0), new(3.9989, 0, 0), new(5, 1, 0)], knots, knots);
        var repaired = SplineControlRepair.Unfold(authored, Tolerance);
        await Assert.That(repaired.ControlPoints[4]).IsEqualTo(new Point3d(3.9994, 0, 0));
        for (var i = 0; i < authored.ControlPoints.Length; i++)
            await Assert.That(repaired.ControlPoints[i].OffsetFrom(authored.ControlPoints[i]).Length).IsLessThanOrEqualTo(Tolerance);
    }
}
