using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class OffsetAssociationTests
{
    [Test]
    public async Task Should_rebuild_a_turning_line_before_solving_its_attached_point()
    {
        var native = NativeCase.Read("line-rotates-with-an-attached-point");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(8, 0)), new(new(0, 2)), new(new(8, 2)), new(new(0, 2))];
        SketchSegment2d[] lines = [new(0, 1), new(2, 3)];
        SketchOffset2d[] offsets = [new(Segment(0), Segment(1), 2)];
        var start = SketchConstraintSolver.SolveWithOffsets(Request(points, lines, 0), offsets);
        var result = SketchConstraintSolver.SolveWithOffsets(Request(start.Points.AsSpan(), lines, Math.PI / 2), offsets, start);

        await Assert.That(start.Succeeded).IsTrue();
        await Match(result, native, 2, 3, 4);
        await Assert.That(result.Segments.SequenceEqual(lines)).IsTrue();
        await Assert.That(result.Points[2].IsFixed).IsFalse();
        await Assert.That(result.PointDetermined[2]).IsTrue();

        static SketchSolveRequest2d Request(ReadOnlySpan<SketchPoint2d> points, ReadOnlySpan<SketchSegment2d> lines, double angle) => new(points)
        {
            Segments = lines,
            SegmentConstraints = new SegmentConstraint2d[] { new(SegmentConstraintKind.Length, 0) { Value = 8 }, new(SegmentConstraintKind.Angle, 0) { Value = angle } },
            PointConstraints = new PointConstraint2d[] { new(PointConstraintKind.Coincident, 2, 4) },
            SegmentRelations = new SegmentRelation2d[] { new(SegmentRelationKind.Parallel, 0, 1) },
        };
    }

    [Test]
    public async Task Should_hold_only_the_circle_radius_that_is_derived()
    {
        var native = NativeCase.Read("circle-shares-its-movable-center-and-driven-radius");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 3))];
        var result = SketchConstraintSolver.SolveWithOffsets(new(points)
        {
            Circles = [new(1, 5), new(1, 3)],
            PointConstraints = [new(PointConstraintKind.DistanceX, 0, 1) { Value = 7 }],
            CircleConstraints = [new(CircleConstraintKind.Radius, 0) { Value = 6 }],
        }, [new(Circle(0), Circle(1), -3)]);

        await Match(result, native, 1);
        await Assert.That(result.Circles[0].Radius).IsEqualTo(native.Radii[0]).Within(1e-7);
        await Assert.That(result.Circles[1].Radius).IsEqualTo(native.Radii[1]).Within(1e-7);
        await Assert.That(result.RadiusDetermined[1]).IsTrue();
        await Assert.That(result.PointDetermined[1]).IsFalse();
    }

    [Test]
    public async Task Should_offset_a_reversed_arc_on_the_correct_side_after_a_source_move()
    {
        var native = NativeCase.Read("reversed-arc-follows-its-translated-source");
        SketchPoint2d[] points =
        [new(new(1, 2), true), new(new(6, 2), true), new(new(1, 7), true), new(new(8, 2)), new(new(1, 9))];
        SketchArc2d[] arcs = [new(0, 1, 2), new(0, 3, 4, IsReversed: true)];
        SketchOffset2d[] offsets = [new(Arc(0), Arc(1), 2, Forward: false)];
        var original = SketchConstraintSolver.SolveWithOffsets(new(points) { Arcs = arcs }, offsets);
        points[0] = new(new(4, 1), true);
        points[1] = new(new(9, 1), true);
        points[2] = new(new(4, 6), true);
        var result = SketchConstraintSolver.SolveWithOffsets(new(points) { Arcs = arcs }, offsets, original);

        await Assert.That(original.Succeeded).IsTrue();
        await Match(result, native, 0, 3, 4);
        await Assert.That(result.Arcs[1].IsReversed).IsTrue();
        await Assert.That(result.Points[0].Position.DistanceTo(result.Points[3].Position)).IsEqualTo(native.Radii[0]).Within(1e-7);
    }

    [Test]
    public async Task Should_leave_an_arc_center_free_when_its_offset_uses_that_center()
    {
        SketchPoint2d[] points = [new(new(0, 0)), new(new(5, 0), true), new(new(0, 5), true), new(new(3, 0)), new(new(0, 3))];
        var result = SketchConstraintSolver.SolveWithOffsets(new(points) { Arcs = [new(0, 1, 2), new(0, 3, 4)] },
            [new(Arc(0), Arc(1), 2)]);

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(1);
        await Assert.That(result.PointDetermined[0]).IsFalse();
    }

    [Test]
    public async Task Should_roll_back_every_output_when_an_offset_radius_collapses()
    {
        var native = NativeCase.Read("collapsed-circle-refuses-the-update");
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(4, 0), true), new(new(0, 2)), new(new(4, 2))];
        var request = new SketchSolveRequest2d(points)
        {
            Circles = [new(0, 5), new(0, 3)], Segments = [new(0, 1), new(2, 3)],
        };
        var previous = SketchConstraintSolver.SolveWithOffsets(request, [new(Segment(0), Segment(1), 2), new(Circle(0), Circle(1), 2)]);
        var result = SketchConstraintSolver.SolveWithOffsets(request, [new(Segment(0), Segment(1), 4), new(Circle(0), Circle(1), 5)], previous);

        await Assert.That(previous.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.FailingOffsets.Single()).IsEqualTo(Circle(1));
        await Assert.That(result.Points.SequenceEqual(previous.Points)).IsTrue();
        await Assert.That(result.Circles.SequenceEqual(previous.Circles)).IsTrue();
        await Assert.That(result.Circles[1].Radius).IsEqualTo(native.Radii[0]).Within(1e-7);
    }

    [Test]
    public async Task Should_rebuild_dependent_offsets_in_source_order()
    {
        var native = NativeCase.Read("dependent-lines-follow-source-order");
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(5, 0), true), new(new(0, 1)), new(new(5, 1)), new(new(5, 10)), new(new(0, 10))];
        var result = SketchConstraintSolver.SolveWithOffsets(new(points) { Segments = [new(0, 1), new(2, 3), new(4, 5)] },
            [new(Segment(1), Segment(2), 3, Forward: false), new(Segment(0), Segment(1), 2)]);

        await Match(result, native, 4, 5);
    }

    [Test]
    public async Task Should_settle_the_source_when_an_attachment_to_its_old_offset_would_block_the_edit()
    {
        var native = NativeCase.Read("stale-offset-attachment-blocks-source-edit");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(8, 0)), new(new(0, 2)), new(new(8, 2))];
        SketchSegment2d[] segments = [new(0, 1), new(2, 3)];
        SketchOffset2d[] offsets = [new(Segment(0), Segment(1), 2)];
        SegmentConstraint2d[] dimensions = [new(SegmentConstraintKind.Horizontal, 0), new(SegmentConstraintKind.Length, 0) { Value = 8 }];
        SegmentRelation2d[] relations = [new(SegmentRelationKind.EqualLength, 0, 1)];
        var previous = SketchConstraintSolver.SolveWithOffsets(new(points)
        {
            Segments = segments, SegmentConstraints = dimensions, SegmentRelations = relations,
        }, offsets);
        dimensions[1] = dimensions[1] with { Value = 12 };
        var result = SketchConstraintSolver.SolveWithOffsets(new(previous.Points.AsSpan())
        {
            Segments = segments, SegmentConstraints = dimensions, SegmentRelations = relations,
        }, offsets, previous);

        await Assert.That(previous.Succeeded).IsTrue();
        await Match(result, native, 1, 2, 3);
        await Assert.That(result.GetSegmentLength(0)).IsEqualTo(result.GetSegmentLength(1)).Within(1e-7);
    }

    /// <summary>Continues a tangent attachment on its original side when the source rotates or the offset distance changes.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_continue_a_tangent_attachment_as_the_offset_moves(bool moveDistance)
    {
        var native = NativeCase.Read(moveDistance ? "tangent-keeps-its-side-as-the-offset-distance-changes" :
            "tangent-keeps-its-side-on-a-turning-offset");
        SketchPoint2d[] points =
            [new(new(0, 0), true), new(new(8, 0)), new(new(0, 2)), new(new(8, 2)), new(new(0, 3))];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1), new(2, 3), new(2, 4)],
            Circles = [new(4, 1)],
            SegmentConstraints = [new(SegmentConstraintKind.Length, 0) { Value = 8 }, new(SegmentConstraintKind.Angle, 0)],
            SegmentRelations = [new(SegmentRelationKind.Perpendicular, 1, 2)],
            CurvePairConstraints = [new(CurvePairConstraintKind.Tangent, Segment(1), Circle(0))],
            CircleConstraints = [new(CircleConstraintKind.Radius, 0) { Value = 1 }],
        };
        SketchOffset2d[] offsets = [new(Segment(0), Segment(1), 2)];
        var previous = SketchConstraintSolver.SolveWithOffsets(request, offsets);
        var edited = moveDistance ? request : request with
        {
            SegmentConstraints = [request.SegmentConstraints[0], new(SegmentConstraintKind.Angle, 0) { Value = 5 * Math.PI / 6 }],
        };
        var result = SketchConstraintSolver.SolveWithOffsets(edited,
            moveDistance ? [new(Segment(0), Segment(1), 6)] : offsets, previous);

        await Assert.That(previous.Succeeded).IsTrue();
        await Match(result, native, 1, 2, 3, 4);
        await Assert.That(result.OffsetContinuationSteps).IsGreaterThan(0);
        await Assert.That(result.Points[2].IsFixed).IsFalse();
    }

    /// <summary>Keeps a line tangent at the start of a rotating offset arc on its original directed side.</summary>
    [Test]
    public async Task Should_continue_a_tangent_line_around_a_turning_offset_arc()
    {
        var native = NativeCase.Read("tangent-line-follows-a-turning-offset-arc");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 0), true), new(new(0, 5), true),
            new(new(4, 0)), new(new(0, 4)), new(new(4, 3))];
        var previous = SketchConstraintSolver.SolveWithOffsets(Request(points), [new(Arc(0), Arc(1), 1)]);
        var (sin, cos) = Math.SinCos(5 * Math.PI / 6);
        var edited = previous.Points.ToArray();
        edited[1] = new(new(5 * cos, 5 * sin), true);
        edited[2] = new(new(-5 * sin, 5 * cos), true);
        var result = SketchConstraintSolver.SolveWithOffsets(Request(edited), [new(Arc(0), Arc(1), 1)], previous);

        await Assert.That(previous.Succeeded).IsTrue();
        await Match(result, native, 3, 4, 5);
        await Assert.That(result.OffsetContinuationSteps).IsGreaterThan(0);

        static SketchSolveRequest2d Request(ReadOnlySpan<SketchPoint2d> points) => new(points)
        {
            Arcs = new SketchArc2d[] { new(0, 1, 2), new(0, 3, 4) },
            Segments = new SketchSegment2d[] { new(3, 5) },
            SegmentConstraints = new SegmentConstraint2d[] { new(SegmentConstraintKind.Length, 0) { Value = 3 } },
            CurvePairConstraints = new CurvePairConstraint2d[] { new(CurvePairConstraintKind.Tangent, Arc(1), Segment(0)) },
        };
    }

    /// <summary>Retains the accepted geometry when an attachment loses its intersection before the final offset.</summary>
    [Test]
    public async Task Should_roll_back_a_walk_that_cannot_reach_the_offset_distance()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(8, 0), true), new(new(0, 2)),
            new(new(8, 2)), new(new(Math.Sqrt(21), 2))];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1), new(2, 3)],
            PointConstraints = [new(PointConstraintKind.Distance, 0, 4) { Value = 5 }],
            PointCurveConstraints = [new(PointCurveConstraintKind.OnCurve, 4, Segment(1))],
        };
        var previous = SketchConstraintSolver.SolveWithOffsets(request, [new(Segment(0), Segment(1), 2)]);
        var result = SketchConstraintSolver.SolveWithOffsets(request, [new(Segment(0), Segment(1), 6)], previous);

        await Assert.That(previous.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Points.SequenceEqual(previous.Points)).IsTrue();
        await Assert.That(result.FailingConstraints.IsEmpty).IsFalse();
        await Assert.That(result.OffsetContinuationSteps).IsEqualTo(0);
    }

    [Test]
    public async Task Should_report_an_attachment_constraint_at_its_original_address_and_keep_the_stored_pose()
    {
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(4, 0), true), new(new(0, 2)), new(new(4, 2)), new(new(0, 2), true)];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1), new(2, 3)],
            SegmentRelations = [new(SegmentRelationKind.Parallel, 0, 1)],
            PointConstraints = [new(PointConstraintKind.Coincident, 2, 4)],
            ConstraintOrder = [new(SketchConstraintFamily2d.SegmentRelation, 0), new(SketchConstraintFamily2d.Point, 0)],
        };
        var previous = SketchConstraintSolver.SolveWithOffsets(request, [new(Segment(0), Segment(1), 2)]);
        var result = SketchConstraintSolver.SolveWithOffsets(request, [new(Segment(0), Segment(1), 3)], previous);

        await Assert.That(previous.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.FailingConstraints.Single()).IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0));
        await Assert.That(result.Points.SequenceEqual(previous.Points)).IsTrue();
    }

    private static async Task Match(SketchSolveResult2d result, NativeCase native, params int[] indices)
    {
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.Degrees);
        for (var index = 0; index < indices.Length; index++)
            await Assert.That(result.Points[indices[index]].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-7);
    }

    private static SketchCurveRef2d Segment(int index) => new(SketchCurveKind2d.Segment, index);

    private static SketchCurveRef2d Circle(int index) => new(SketchCurveKind2d.Circle, index);

    private static SketchCurveRef2d Arc(int index) => new(SketchCurveKind2d.Arc, index);

    private sealed record NativeCase(string Name, bool Succeeded, int Degrees, double[][] Points, double[] Radii)
    {
        internal static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "offset_associations.solidcraft.json");
            using var input = File.OpenRead(path);
            var reference = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
            if (reference?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The offset reference must match the SolidCraft pin.");

            return reference.Cases.Single(observation => observation.Name == name);
        }

        internal Point2d PointAt(int index) => new(Points[index][0], Points[index][1]);
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
}
