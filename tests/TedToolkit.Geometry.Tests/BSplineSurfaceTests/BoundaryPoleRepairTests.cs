// Adapts SolidCore's solidcore-step/src/topology_tests.rs near-pole control-line regression. See NOTICE.

namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class BoundaryPoleRepairTests
{
    private const double Reach = .001;
    private static readonly Point3d Apex = new(0, 0, 10);

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_move_a_near_pole_within_the_control_displacement_bound(bool rational)
    {
        double[] weights = rational ? [1, 1, .5, .5, 2, 2] : [];
        var original = Fan([.0002, -.0001, .00005], weights);
        var repaired = original.RepairBoundaryPoles(Reach, []);
        var controls = repaired.ControlPoints.ToArray();
        var originalControls = original.ControlPoints.ToArray();
        await Assert.That(repaired.Weights.ToArray()).IsEquivalentTo(weights);

        var pole = controls[1];
        await Assert.That(pole.X).IsEqualTo(.00005).Within(1e-18);
        for (var i = 0; i < 3; i++)
        {
            await Assert.That(controls[2 * i]).IsEqualTo(originalControls[2 * i]);
            await Assert.That(controls[2 * i + 1]).IsEqualTo(pole);
        }

        var farthest = originalControls.Where((_, i) => i % 2 == 1).Max(point => point.OffsetFrom(pole).Length);
        var largestMovement = 0d;
        for (var i = 0; i <= 20; i++)
        for (var j = 0; j <= 20; j++)
        {
            var u = i / 20d;
            var v = j / 20d;
            largestMovement = Math.Max(largestMovement, original.Evaluate(u, v).OffsetFrom(repaired.Evaluate(u, v)).Length);
        }
        await Assert.That(largestMovement).IsLessThanOrEqualTo(farthest + 1e-14);
        await Assert.That(repaired.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, 1, out var collapsed) && collapsed).IsTrue();
    }

    [Test]
    public async Task Should_choose_the_closest_incident_vertex_and_handle_each_parameter_direction()
    {
        var original = Fan([.0002, -.0001, .00005]);
        var supplied = new Point3d(.00005, 0, 10);
        Point3d[] vertices = [new(5, 0, 0), Apex, supplied];
        var chosen = original.RepairBoundaryPoles(Reach, vertices);
        await Assert.That(chosen.ControlPoints.ToArray().Where((_, i) => i % 2 == 1).All(point => point == supplied)).IsTrue();

        var transposed = original.SwapUV().ReverseU().RepairBoundaryPoles(Reach, [Apex]);
        await Assert.That(transposed.ControlPoints[..3].ToArray().All(point => point == Apex)).IsTrue();
        await Assert.That(transposed.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.V, 0, out var collapsed) && collapsed).IsTrue();

        var sameCentroid = original.RepairBoundaryPoles(Reach, [new(0, 0, 10.01)]);
        await Assert.That(sameCentroid.ControlPoints[1].X).IsEqualTo(.00005).Within(1e-18);
    }

    [Test]
    public async Task Should_preserve_an_exact_pole_when_an_adjacent_side_also_collapses()
    {
        var surface = new BSplineSurface(2, 2,
            [default, new(.0002, 0, 0), new(-.0001, 0, 0), default, new(4, 4, 0), new(4, 7, 0), default, new(8, 4, 0), new(8, 7, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        var repaired = surface.RepairBoundaryPoles(Reach, [new(.00005, 0, 0)]);
        await Assert.That(repaired.ControlPoints[..3].ToArray().All(point => point == default)).IsTrue();
        await Assert.That(repaired.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, 0, out var acrossU) && acrossU).IsTrue();
        await Assert.That(repaired.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.V, 0, out var acrossV) && acrossV).IsTrue();
    }

    [Test]
    public async Task Should_keep_rounding_poles_open_sides_and_slivers_as_authored()
    {
        var exact = Fan([0, 0, 0]);
        var roundedControls = exact.ControlPoints.ToArray();
        roundedControls[3] = new(0, 0, double.BitIncrement(10));
        var rounded = new BSplineSurface(2, 1, roundedControls, exact.KnotsU, exact.KnotsV);
        var near = Fan([.0002, -.0001, .00005]);
        var unclamped = BSplineSurface.CreateUnclamped(2, 1, near.ControlPoints, near.KnotsU, [0, 0, 1, 2]);
        var sliver = new BSplineSurface(1, 1, [default, Apex, new(.005, 0, 0), new(.0005, 0, 10)],
            [0, 0, 1, 1], [0, 0, 1, 1]);

        foreach (var surface in new[] { exact, rounded, Fan([.002, 0, 0]), unclamped, sliver })
            await Assert.That(ReferenceEquals(surface, surface.RepairBoundaryPoles(Reach, []))).IsTrue();
    }

    private static BSplineSurface Fan(double[] offsets, double[]? weights = null) => new(2, 1,
        [new(-5, 0, 0), new(offsets[0], 0, 10), new(0, -5, 0), new(offsets[1], 0, 10), new(5, 0, 0), new(offsets[2], 0, 10)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1], weights);
}
