namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class SolveWithPointTargetsTests
{
    /// <summary>Holds both targets, carries the coincident point, and reports freedoms after releasing the holds.</summary>
    [Test]
    public async Task Should_apply_multiple_exact_targets_and_restore_their_freedoms()
    {
        var native = PointTargetReference.Read("held-coincident-points");
        SketchPoint2d[] points = [new(new(2, 3)), new(new(2, 3)), new(new(8, 1))];
        PointConstraint2d[] constraints = [new(PointConstraintKind.Coincident, 0, 1)];
        var before = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PointConstraints = constraints });
        var result = SketchConstraintSolver.SolveWithPointTargets(
            new SketchSolveRequest2d(points) { PointConstraints = constraints }, before, [new(0, new(3, 7)), new(2, new(9, 2))]);

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(before.DegreesOfFreedom);
        for (var index = 0; index < points.Length; index++)
        {
            await Assert.That(result.Points[index].IsFixed).IsFalse();
            await Assert.That(result.Points[index].Position).IsEqualTo(native.PointAt(index));
        }

        await Assert.That(points[0].Position).IsEqualTo(new Point2d(2, 3));
    }

    /// <summary>Keeps the far end near its starting point while a point on the line follows the changing line.</summary>
    [Test]
    public async Task Should_move_the_sliding_point_instead_of_swinging_the_far_endpoint()
    {
        var native = PointTargetReference.Read("held-endpoint-and-sliding-point");
        SketchPoint2d[] points = [new(new(40, 30)), new(new(0, 30)), new(new(20, 30)), new(new(20, 0))];
        SketchSegment2d[] segments = [new(0, 1), new(2, 3)];
        PointCurveConstraint2d[] constraints = [new(PointCurveConstraintKind.OnCurve, 2, new(SketchCurveKind2d.Segment, 0))];
        var before = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = segments, PointCurveConstraints = constraints,
        });
        var result = SketchConstraintSolver.SolveWithPointTargets(new SketchSolveRequest2d(points)
        {
            Segments = segments, PointCurveConstraints = constraints,
        }, before, [new(1, new(1, 31))]);

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points[0].Position.DistanceTo(native.PointAt(0))).IsLessThan(0.1);
        await Assert.That(result.Points[1].Position).IsEqualTo(native.PointAt(1));
        await Assert.That(result.Points[2].Position.DistanceTo(native.PointAt(2))).IsLessThan(0.1);
        await Assert.That(result.Points[3].Position).IsEqualTo(native.PointAt(3));
        await Assert.That(result.GetPointLineDistance(2, 0)).IsLessThan(1e-8);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(before.DegreesOfFreedom);
    }

    /// <summary>Reports the violated distance and rolls back the independent point when one of two holds is impossible.</summary>
    [Test]
    public async Task Should_roll_back_every_point_when_a_required_target_cannot_be_reached()
    {
        var native = PointTargetReference.Read("impossible-held-distance");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 0)), new(new(8, 1))];
        PointConstraint2d[] constraints = [new(PointConstraintKind.Distance, 0, 1) { Value = 5 }];
        var before = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PointConstraints = constraints });
        var result = SketchConstraintSolver.SolveWithPointTargets(
            new SketchSolveRequest2d(points) { PointConstraints = constraints }, before, [new(1, new(8, 0)), new(2, new(9, 2))]);

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points.SequenceEqual(before.Points)).IsTrue();
        await Assert.That(result.FailingConstraints.Single()).IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0));
    }

    /// <summary>Retains the coordinate of a center fixed by its circle and identifies an incompatible exact alias.</summary>
    [Test]
    public async Task Should_respect_fixed_curve_geometry_when_holding_an_alias()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(0, 0))];
        PointConstraint2d[] constraints = [new(PointConstraintKind.Coincident, 0, 1)];
        SketchCircle2d[] circles = [new(0, 5, IsFixed: true)];
        var before = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            PointConstraints = constraints, Circles = circles,
        });
        var result = SketchConstraintSolver.SolveWithPointTargets(new SketchSolveRequest2d(points)
        {
            PointConstraints = constraints, Circles = circles,
        }, before, [new(1, new(1, 0))]);

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Points.SequenceEqual(before.Points)).IsTrue();
        await Assert.That(result.Circles.SequenceEqual(before.Circles)).IsTrue();
        await Assert.That(result.FailingConstraints.Single()).IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0));
    }

    /// <summary>Rejects the other solution of an unsigned distance when one endpoint lies on a rail through symmetry.</summary>
    [Test]
    public async Task Should_report_a_flipped_distance_with_indirect_line_membership()
    {
        var native = PointTargetReference.Read("reverse-a-distance-from-an-indirectly-collinear-point");
        SketchPoint2d[] points =
        [
            new(new(0, 0), true), new(new(8, 6), true), new(new(2.4, 1.8), true), new(new(1.8, 2.6), true),
            new(new(4.8, 3.6)), new(new(6.4, 4.8)),
        ];
        SketchSegment2d[] segments = [new(0, 1), new(2, 3)];
        PointConstraint2d[] distances = [new(PointConstraintKind.Distance, 4, 5) { Value = 2 }];
        PointCurveConstraint2d[] relations =
        [
            new(PointCurveConstraintKind.Symmetric, 0, new(SketchCurveKind2d.Segment, 1)) { OtherPoint = 4 },
            new(PointCurveConstraintKind.OnCurve, 5, new(SketchCurveKind2d.Segment, 0)),
        ];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = segments, PointConstraints = distances, PointCurveConstraints = relations,
        };
        var before = SketchConstraintSolver.Solve(request);
        var wrongSide = native.PointAt(1);
        var result = SketchConstraintSolver.SolveWithPointTargets(request, before, [new(5, wrongSide)]);

        points[5] = new(wrongSide);
        var alternate = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = segments, PointConstraints = distances, PointCurveConstraints = relations,
        });

        await Assert.That(alternate.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(alternate.Points[5].Position.DistanceTo(native.PointAt(1))).IsLessThan(1e-8);
        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Points.SequenceEqual(before.Points)).IsTrue();
        await Assert.That(!result.FoldedConstraints.IsEmpty).IsEqualTo(native.Folded);
        await Assert.That(result.FoldedConstraints.Single()).IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0));
    }

    /// <summary>Keeps the intersection on its authored side of the directed anchors after a large numeric target change.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reconstruct_the_same_distance_branch_after_an_anchor_moves(bool asSegments)
    {
        var native = PointTargetReference.Read(asSegments ? "retain-the-joint-side-of-reversed-length-anchors" :
            "retain-the-apex-side-of-a-reversed-base");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(40, 0)), new(new(20, 15))];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = asSegments ? [new(0, 2), new(1, 2)] : [],
            SegmentConstraints = asSegments
                ? [new(SegmentConstraintKind.Length, 0) { Value = 25 }, new(SegmentConstraintKind.Length, 1) { Value = 25 }]
                : [],
            PointConstraints = asSegments ? [] :
            [
                new(PointConstraintKind.Distance, 0, 2) { Value = 25 },
                new(PointConstraintKind.Distance, 1, 2) { Value = 25 },
            ],
        };
        var before = SketchConstraintSolver.Solve(request);
        var moved = SketchConstraintSolver.SolveWithPointTargets(request, before, [new(1, new(-40, 0))]);
        var restored = SketchConstraintSolver.SolveWithPointTargets(request, moved, [new(1, new(40, 0))]);

        await Assert.That(moved.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(moved.DegreesOfFreedom).IsEqualTo(before.DegreesOfFreedom);
        for (var index = 0; index < points.Length; index++)
            await Assert.That(moved.Points[index].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-8);
        await Assert.That(restored.Succeeded).IsTrue();
        await Assert.That(restored.Points[2].Position.DistanceTo(points[2].Position)).IsLessThan(1e-8);
    }

    /// <summary>Uses a point placed by two driving distances as an anchor for the next pair.</summary>
    [Test]
    public async Task Should_propagate_the_authored_branch_through_an_indirect_anchor()
    {
        var native = PointTargetReference.Read("retain-a-branch-through-an-indirect-anchor");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(40, 0)), new(new(20, 15)), new(new(8, 14))];
        var request = new SketchSolveRequest2d(points)
        {
            PointConstraints =
            [
                new(PointConstraintKind.Distance, 0, 2) { Value = 25 },
                new(PointConstraintKind.Distance, 1, 2) { Value = 25 },
                new(PointConstraintKind.Distance, 0, 3) { Value = Math.Sqrt(260) },
                new(PointConstraintKind.Distance, 2, 3) { Value = Math.Sqrt(145) },
            ],
        };
        var before = SketchConstraintSolver.Solve(request);
        var moved = SketchConstraintSolver.SolveWithPointTargets(request, before, [new(1, new(-40, 0))]);

        await Assert.That(moved.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(moved.DegreesOfFreedom).IsEqualTo(before.DegreesOfFreedom);
        for (var index = 0; index < points.Length; index++)
            await Assert.That(moved.Points[index].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-8);
    }

    /// <summary>Reconstructs a circle and line intersection from the direction of a coincident anchor.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_branch_of_mixed_loci_with_a_coincident_anchor(bool useCircle)
    {
        var native = PointTargetReference.Read(useCircle ? "retain-the-branch-of-a-line-and-circle" :
            "retain-the-branch-of-a-line-and-distance");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(12, 0)), new(new(12, 0)), new(new(5, 0))];
        var coincidence = new PointConstraint2d(PointConstraintKind.Coincident, 1, 2);
        var onLine = new PointCurveConstraint2d(PointCurveConstraintKind.OnCurve, 3, new(SketchCurveKind2d.Segment, 0));
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 2)],
            Circles = useCircle ? [new(0, 5, IsFixed: true)] : [],
            PointConstraints = useCircle ? [coincidence] : [coincidence, new(PointConstraintKind.Distance, 0, 3) { Value = 5 }],
            PointCurveConstraints = useCircle
                ? [onLine, new(PointCurveConstraintKind.OnCurve, 3, new(SketchCurveKind2d.Circle, 0))]
                : [onLine],
        };
        var before = SketchConstraintSolver.Solve(request);
        var moved = SketchConstraintSolver.SolveWithPointTargets(request, before, [new(1, new(-12, 0))]);

        await Assert.That(moved.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(moved.DegreesOfFreedom).IsEqualTo(before.DegreesOfFreedom);
        for (var index = 0; index < points.Length; index++)
            await Assert.That(moved.Points[index].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-8);
    }
}
