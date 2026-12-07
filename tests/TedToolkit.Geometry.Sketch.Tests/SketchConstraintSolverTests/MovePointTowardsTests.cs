namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class MovePointTowardsTests
{
    /// <summary>Follows a free coordinate while preserving its locked ordinate and the position of a disconnected point.</summary>
    [Test]
    public async Task Should_project_the_target_to_the_axis_of_available_motion()
    {
        var native = PointTargetReference.Read("axis-target-retains-locked-coordinate");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 0)), new(new(8, 1))];
        PointConstraint2d[] constraints = [new(PointConstraintKind.Horizontal, 0, 1)];
        var before = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PointConstraints = constraints });
        var result = SketchConstraintSolver.MovePointTowards(
            new SketchSolveRequest2d(points) { PointConstraints = constraints }, before, new(1, new(7, 2)), 2);

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points[1].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-6);
        await Assert.That(result.Points[2].Position).IsEqualTo(native.PointAt(1));
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(before.DegreesOfFreedom);
    }

    /// <summary>Moves on a circular locus toward a target off the circle, including when the first-order target gradient vanishes.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reach_a_nearby_feasible_pose_on_a_circle(bool startsOppositeTarget)
    {
        var native = PointTargetReference.Read(startsOppositeTarget ? "circle-target-opposite-the-start" : "circle-target-outside-the-locus");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(startsOppositeTarget ? -5 : 5, 0)), new(new(8, 1))];
        PointConstraint2d[] constraints = [new(PointConstraintKind.Distance, 0, 1) { Value = 5 }];
        var before = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PointConstraints = constraints });
        var result = SketchConstraintSolver.MovePointTowards(new SketchSolveRequest2d(points) { PointConstraints = constraints },
            before, new(1, startsOppositeTarget ? new(8, 0) : new(3, 9)), 2);

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points[1].Position.DistanceTo(native.PointAt(0))).IsLessThan(3e-5);
        await Assert.That(result.Points[1].Position.DistanceTo(result.Points[0].Position)).IsEqualTo(5).Within(1e-9);
        await Assert.That(result.Points[2].Position).IsEqualTo(native.PointAt(1));
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(before.DegreesOfFreedom);
    }

    /// <summary>Leaves a uniquely determined point at its solved position when the target is unreachable.</summary>
    [Test]
    public async Task Should_keep_the_solution_when_the_target_point_has_no_freedom()
    {
        var native = PointTargetReference.Read("no-freedom-for-point-target");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 0))];
        PointConstraint2d[] constraints =
        [
            new(PointConstraintKind.Horizontal, 0, 1),
            new(PointConstraintKind.DistanceX, 0, 1) { Value = 3 },
        ];
        var before = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PointConstraints = constraints });
        var result = SketchConstraintSolver.MovePointTowards(
            new SketchSolveRequest2d(points) { PointConstraints = constraints }, before, new(1, new(7, 2)), 2);

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points[1].Position).IsEqualTo(native.PointAt(0));
        await Assert.That(result.PointDetermined[1]).IsTrue();
    }

    /// <summary>Returns the progress toward a forbidden reversal that remains feasible and keeps the line's direction.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_improving_candidates_before_a_line_reversal(bool tangent)
    {
        var native = PointTargetReference.Read(tangent ? "keep-progress-before-a-reversed-tangent" : "keep-progress-before-a-reversed-line");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 0)), new(new(0, 5), true)];
        SketchSegment2d[] segments = [new(0, 1)];
        SegmentConstraint2d[] alignment = [new(SegmentConstraintKind.Horizontal, 0)];
        var line = new SketchCurveRef2d(SketchCurveKind2d.Segment, 0);
        var request = new SketchSolveRequest2d(points)
        {
            Segments = segments,
            SegmentConstraints = alignment,
            Circles = tangent ? [new(2, 5, IsFixed: true)] : [],
            CurvePairConstraints = tangent ? [new(CurvePairConstraintKind.Tangent, line, new(SketchCurveKind2d.Circle, 0))] : [],
            PointCurveConstraints = tangent ? [] : [new(PointCurveConstraintKind.LineDistance, 2, line) { Value = 5 }],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.MovePointTowards(request, before, new(1, new(-5, 0)), 2);

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points[1].Position.X).IsGreaterThan(0);
        await Assert.That(result.Points[1].Position.DistanceTo(native.PointAt(0))).IsLessThan(0.02);
        await Assert.That(result.Points[2].Position).IsEqualTo(native.PointAt(1));
        await Assert.That(result.GetPointLineDistance(2, 0)).IsEqualTo(5).Within(1e-8);
    }
}
