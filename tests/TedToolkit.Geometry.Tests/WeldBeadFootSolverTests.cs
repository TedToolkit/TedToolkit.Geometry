namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadFootSolverTests
{
    [Test]
    [Arguments(false, 4d, 0d)]
    [Arguments(true, 4d, .03d)]
    [Arguments(false, 8d, 6.26d)]
    public async Task Should_solve_the_selected_cylinder_branch_at_the_chord_distance(bool reverse, double leg, double angle)
    {
        const double radius = 5;
        var cylinder = new CylinderSurface3d(Frame3d.Identity, radius);
        var solver = new WeldBeadFootSolver(cylinder, reverse);
        var tangent = new Vector3d(0, 0, 1);
        var root = cylinder.Evaluate(angle, 3);
        var solved = solver.TryFindFoot(root, tangent, leg, out var foot, out var failure);
        await Assert.That(solved).IsTrue().Because(failure.ToString());

        var shift = 2 * Math.Asin(leg / (2 * radius)) * (reverse ? 1 : -1);
        var expected = cylinder.Evaluate(angle + shift, 3);
        await Assert.That(foot.Point.OffsetFrom(expected).Length).IsEqualTo(0).Within(1e-9);
        await Assert.That(foot.Point.OffsetFrom(root).Length).IsEqualTo(leg).Within(1e-9);

        var nextRoot = cylinder.Evaluate(angle + .02, 4);
        var followed = solver.TryFindFoot(nextRoot, tangent, leg, out var next, out failure, foot);
        await Assert.That(followed).IsTrue().Because(failure.ToString());
        await Assert.That(next.Point.OffsetFrom(cylinder.Evaluate(angle + .02 + shift, 4)).Length).IsEqualTo(0).Within(1e-9);
    }

    [Test]
    public async Task Should_refuse_a_toe_beyond_a_bounded_support_and_a_root_off_the_surface()
    {
        var plane = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var solver = new WeldBeadFootSolver(plane);
        var root = new Point3d(.5, .25, 0);
        var tangent = new Vector3d(1, 0, 0);
        var onRim = solver.TryFindFoot(root, tangent, .75, out var toe, out var failure);
        await Assert.That(onRim).IsTrue().Because(failure.ToString());
        await Assert.That(toe.Point.OffsetFrom(new(.5, 1, 0)).Length).IsEqualTo(0).Within(1e-10);

        var pastRim = solver.TryFindFoot(root, tangent, .8, out _, out failure);
        await Assert.That(pastRim).IsFalse();
        await Assert.That(failure).IsEqualTo(WeldBeadFootRefusal.NoToe);

        var offSupport = solver.TryFindFoot(new(.5, .25, .01), tangent, .5, out _, out failure);
        await Assert.That(offSupport).IsFalse();
        await Assert.That(failure).IsEqualTo(WeldBeadFootRefusal.RootOffSupport);
    }

    [Test]
    public async Task Should_evaluate_a_shared_station_on_a_circular_joint_between_a_plate_and_a_cylinder()
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var leader = new CircularArc3d(new(Frame3d.Identity, 5), -.3, .6);
        var evaluator = new WeldBeadStationEvaluator(leader, new(cylinder), new(plane));
        var initial = evaluator.TryEvaluate(-.15, 2, 1.25, out var previous, out var failure);
        await Assert.That(initial).IsTrue().Because(failure.ToString());

        const double parameter = .45;
        var solved = evaluator.TryEvaluate(parameter, 2, 1.25, out var station, out failure, previous);
        await Assert.That(solved).IsTrue().Because(failure.ToString());
        var root = leader.Circle.Evaluate(parameter);
        var tangent = new Vector3d(-Math.Sin(parameter), Math.Cos(parameter), 0);
        await Assert.That(station.Root).IsEqualTo(root);
        await Assert.That(station.Tangent.Subtract(tangent).Length).IsEqualTo(0).Within(1e-12);
        await Assert.That(station.First.Point.OffsetFrom(root.Along(new(0, 0, 1), 2)).Length).IsEqualTo(0).Within(1e-9);
        var expectedSecond = new Point3d(3.75 * Math.Cos(parameter), 3.75 * Math.Sin(parameter), 0);
        await Assert.That(station.Second.Point.OffsetFrom(expectedSecond).Length).IsEqualTo(0).Within(1e-9);

        var outside = evaluator.TryEvaluate(.7, 2, 1.25, out _, out failure);
        await Assert.That(outside).IsFalse();
        await Assert.That(failure.Reason).IsEqualTo(WeldBeadStationRefusal.Leader);
        var badSecond = evaluator.TryEvaluate(.4, 2, 0, out _, out failure);
        await Assert.That(badSecond).IsFalse();
        await Assert.That(failure).IsEqualTo(new WeldBeadStationFailure(WeldBeadStationRefusal.SecondSupport, WeldBeadFootRefusal.Leg));
    }
}
