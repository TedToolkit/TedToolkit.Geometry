// Adapts the control-polygon regressions in SolidCore's solidcore-step/src/topology_tests.rs.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class ControlRepairTests
{
    private const double Tolerance = .001;
    private static readonly double[] CubicKnots = [0, 0, 0, 0, .5, 1, 1, 1, 1];

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_move_a_short_interior_reversal_to_its_neighbor(bool rational)
    {
        var authored = Wiggle(.0005, 0, rational);
        var repaired = SplineControlRepair.Unfold(authored, Tolerance);
        await Assert.That(repaired.ControlPoints[2]).IsEqualTo(new Point3d(4, 0, 0));
        await CheckBounds(authored, repaired, .0005 + 1e-14);
        foreach (var other in new[] { Wiggle(.002, 0), Wiggle(-.0005, 0), Wiggle(.0005, .0002) })
            await Assert.That(ReferenceEquals(SplineControlRepair.Unfold(other, Tolerance), other)).IsTrue();
    }

    [Test]
    public async Task Should_move_a_short_run_onto_its_last_point()
    {
        var authored = new BSplineCurve(3, [default, new(4, 0, 0), new(3.9996, 0, 0), new(3.9992, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var repaired = SplineControlRepair.Unfold(authored, Tolerance);
        await Assert.That(repaired.ControlPoints[1..].ToArray().All(point => point == new Point3d(3.9992, 0, 0))).IsTrue();
        await CheckBounds(authored, repaired, Tolerance);

        var longRun = new BSplineCurve(4, [default, new(4, 0, 0), new(3.9994, 0, 0), new(3.9988, 0, 0), new(3.9985, 0, 0)],
            [0, 0, 0, 0, 0, 1, 1, 1, 1, 1]);
        var constrained = SplineControlRepair.Unfold(longRun, Tolerance);
        for (var i = 0; i < longRun.ControlPoints.Length; i++)
            await Assert.That(constrained.ControlPoints[i].OffsetFrom(longRun.ControlPoints[i]).Length).IsLessThanOrEqualTo(Tolerance);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reflect_a_short_reversed_start_and_retain_its_speed(bool rational)
    {
        var authored = RunOut(.0002, 1e-9, 4, rational);
        var repair = SplineControlRepair.Unfold(authored, Tolerance);
        await Assert.That(repair.ControlPoints[1]).IsEqualTo(new Point3d(.0002, -1e-9, 0));
        var before = authored.EvaluateWithDerivative(0).Derivative;
        var after = repair.EvaluateWithDerivative(0).Derivative;
        await Assert.That(after.X).IsGreaterThan(0);
        await Assert.That(before.X).IsLessThan(0);
        await Assert.That(after.Length).IsEqualTo(before.Length).Within(1e-15);
        await CheckBounds(authored, repair, .0004 + 1e-13);
        foreach (var other in new[] { RunOut(.0006, 0, 4), RunOut(.0002, 0, .0001), RunOut(-.0002, 0, 4) })
            await Assert.That(ReferenceEquals(SplineControlRepair.Unfold(other, Tolerance), other)).IsTrue();
    }

    private static BSplineCurve Wiggle(double back, double aside, bool rational = false) =>
        new(3, [default, new(4, 0, 0), new(4 - back, aside, 0), new(7, 0, 0), new(10, 0, 0)],
            CubicKnots, rational ? [1, .5, 2, 1, 1] : []);

    private static BSplineCurve RunOut(double run, double aside, double second, bool rational = false) =>
        new(3, [default, new(-run, aside, 0), new(second, 0, 0), new(7, 0, 0), new(10, 0, 0)],
            CubicKnots, rational ? [1, .5, 2, 1, 1] : []);

    private static async Task CheckBounds(BSplineCurve authored, BSplineCurve repaired, double bound)
    {
        await Assert.That(repaired.ControlPoints[0]).IsEqualTo(authored.ControlPoints[0]);
        await Assert.That(repaired.ControlPoints[^1]).IsEqualTo(authored.ControlPoints[^1]);
        await Assert.That(repaired.Weights.ToArray().SequenceEqual(authored.Weights.ToArray())).IsTrue();
        await Assert.That(ReferenceEquals(SplineControlRepair.Unfold(repaired, Tolerance), repaired)).IsTrue();
        var worst = Enumerable.Range(0, 201).Max(i => repaired.Evaluate(i / 200d).OffsetFrom(authored.Evaluate(i / 200d)).Length);
        await Assert.That(worst).IsLessThanOrEqualTo(bound);
    }
}
