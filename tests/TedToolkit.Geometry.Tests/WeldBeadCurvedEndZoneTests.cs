namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadCurvedEndZoneTests
{
    [Test]
    public async Task Should_plan_taper_and_round_distances_by_arc_length_on_a_circular_joint()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var joint = new CircularArc3d(new(Frame3d.Identity, 5), -.3, .6);
        var evaluator = new WeldBeadStationEvaluator(joint, new(cylinder), new(plane));
        var span = new ParameterInterval(-.3, .6);
        var accepted = evaluator.TryPlanEndZones(span, 2, 2, .3, WeldBeadEnd.Taper, WeldBeadEnd.Round,
            out var zones, out var failure);
        await Assert.That(accepted).IsTrue().Because(failure.ToString());
        await Assert.That(zones.Length).IsEqualTo(3);
        await Assert.That(zones[0].Interval.Length * 5).IsEqualTo(Math.Sqrt(2) + .3).Within(1e-11);
        await Assert.That(zones[^1].Interval.Length * 5).IsEqualTo(2).Within(1e-11);

        var shortSpan = new ParameterInterval(.1, .6);
        var acceptedShort = evaluator.TryPlanEndZones(shortSpan, 2, 2, .3, WeldBeadEnd.Taper, WeldBeadEnd.Round,
            out var refused, out failure);
        await Assert.That(acceptedShort).IsFalse();
        await Assert.That(refused.IsEmpty).IsTrue();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadStationRefusal.EndZones);
    }

    [Test]
    public async Task Should_locate_the_full_sections_in_a_nonuniform_spline_parameter()
    {
        var first = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var second = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));
        var leader = new BSplineCurve(2, [new(0, 0, 0), new(2, 0, 0), new(100, 0, 0)], [0, 0, 0, 1, 1, 1]);
        var evaluator = new WeldBeadStationEvaluator(leader, new(first), new(second));
        var span = new ParameterInterval(.1, .7);
        var accepted = evaluator.TryPlanEndZones(span, 2, 2, 0, WeldBeadEnd.Taper, WeldBeadEnd.Round,
            out var zones, out var failure);
        await Assert.That(accepted).IsTrue().Because(failure.ToString());
        await Assert.That(zones.Length).IsEqualTo(3);
        var lower = zones[0].Ramp!.Value.FullSectionParameter;
        var upper = zones[^1].Ramp!.Value.FullSectionParameter;
        await Assert.That(leader.Evaluate(lower).X - leader.Evaluate(span.Min).X)
            .IsEqualTo(Math.Sqrt(2)).Within(1e-9);
        await Assert.That(leader.Evaluate(span.Max).X - leader.Evaluate(upper).X)
            .IsEqualTo(2).Within(1e-9);
    }
}
