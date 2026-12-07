using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class DimensionEditTests
{
    /// <summary>Reopens negative X and Y dimensions on the same side after each reaches zero.</summary>
    [Test]
    public async Task Should_keep_both_signed_axis_branches_through_zero()
    {
        var native = ReadCase("axis-distances-through-zero");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(-10, -5))];
        PointConstraint2d[] dimensions =
        [
            new(PointConstraintKind.DistanceX, 0, 1) { Value = 10 },
            new(PointConstraintKind.DistanceY, 0, 1) { Value = 5 },
        ];
        var previous = SketchConstraintSolver.Solve(points, dimensions);
        (int Index, double Value)[] values = [(1, 0), (1, 5), (0, 0), (0, 4)];
        for (var step = 0; step < values.Length; step++)
        {
            var (index, value) = values[step];
            var result = SketchConstraintSolver.SolveAfterDimensionEdit(
                new SketchSolveRequest2d(points) { PointConstraints = dimensions }, previous,
                [new(new(SketchConstraintFamily2d.Point, index), value)]);

            await Assert.That(result.Succeeded).IsEqualTo(native.Steps[step].Kept);
            await AssertPoint(result.Points[1].Position, native.Steps[step].Points[0]);
            dimensions[index] = dimensions[index] with { Value = value };
            previous = result;
        }
    }

    /// <summary>Reopens an aligned point distance along its stored direction.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_keep_the_direction_of_an_aligned_point_distance(bool vertical)
    {
        var native = ReadCase(vertical ? "aligned-vertical-distance-through-zero" : "aligned-horizontal-distance-through-zero");
        SketchPoint2d[] points = [new(new(0, 0), true), new(vertical ? new(0, -5) : new(-5, 0))];
        PointConstraint2d[] dimensions =
        [
            new(vertical ? PointConstraintKind.Vertical : PointConstraintKind.Horizontal, 0, 1),
            new(PointConstraintKind.Distance, 0, 1) { Value = 5 },
        ];
        var previous = SketchConstraintSolver.Solve(points, dimensions);
        for (var step = 0; step < native.Steps.Length; step++)
        {
            var value = step == 0 ? 0 : 5;
            var result = SketchConstraintSolver.SolveAfterDimensionEdit(
                new SketchSolveRequest2d(points) { PointConstraints = dimensions }, previous,
                [new(new(SketchConstraintFamily2d.Point, 1), value)]);

            await Assert.That(result.Succeeded).IsEqualTo(native.Steps[step].Kept);
            await AssertPoint(result.Points[1].Position, native.Steps[step].Points[0]);
            dimensions[1] = dimensions[1] with { Value = value };
            previous = result;
        }
    }

    /// <summary>Rolls back an otherwise possible radius change when a different component cannot solve.</summary>
    [Test]
    public async Task Should_restore_all_geometry_when_a_dimension_transaction_fails()
    {
        var native = ReadCase("failed-edit-restores-an-independent-radius").Steps.Single();
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0), true)];
        SketchCircle2d[] circles = [new(0, 3)];
        PointConstraint2d[] dimensions = [new(PointConstraintKind.Distance, 0, 1) { Value = 4 }];
        CircleConstraint2d[] radii = [new(CircleConstraintKind.Radius, 0) { Value = 3 }];
        var previous = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = circles, PointConstraints = dimensions, CircleConstraints = radii,
        });
        var result = SketchConstraintSolver.SolveAfterDimensionEdit(new SketchSolveRequest2d(points)
        {
            Circles = circles, PointConstraints = dimensions, CircleConstraints = radii,
        }, previous, [new(new(SketchConstraintFamily2d.Point, 0), 5), new(new(SketchConstraintFamily2d.Circle, 0), 6)]);

        await Assert.That(result.Succeeded).IsEqualTo(native.Kept);
        await Assert.That(result.Points.SequenceEqual(previous.Points)).IsTrue();
        await Assert.That(result.Circles[0].Radius).IsEqualTo(native.Radii[0]).Within(1e-7);
        await Assert.That(dimensions[0].Value).IsEqualTo(4);
        await Assert.That(radii[0].Value).IsEqualTo(3);
        await Assert.That(result.FailingConstraints.SequenceEqual(new[] { new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0) }))
            .IsTrue();
    }

    /// <summary>Refuses an edit that satisfies the gap by exchanging the nested circles.</summary>
    [Test]
    public async Task Should_reject_a_dimension_edit_that_reverses_nested_radius_order()
    {
        var native = ReadCase("a-nested-edit-would-reverse-the-radii").Steps.Single();
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 0), true)];
        SketchCircle2d[] circles = [new(0, 10), new(1, 4)];
        CircleConstraint2d[] radii = [new(CircleConstraintKind.Radius, 0) { Value = 10 }, new(CircleConstraintKind.Radius, 1) { Value = 4 }];
        CurvePairConstraint2d[] gaps =
        [
            new(CurvePairConstraintKind.RoundDistance, new(SketchCurveKind2d.Circle, 0), new(SketchCurveKind2d.Circle, 1))
                { Value = 3, GapKind = RoundGapKind.Nested },
        ];
        var previous = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = circles, CircleConstraints = radii, CurvePairConstraints = gaps,
        });
        var result = SketchConstraintSolver.SolveAfterDimensionEdit(new SketchSolveRequest2d(points)
        {
            Circles = circles, CircleConstraints = radii, CurvePairConstraints = gaps,
        }, previous, [new(new(SketchConstraintFamily2d.Circle, 0), 4), new(new(SketchConstraintFamily2d.Circle, 1), 10)]);

        await Assert.That(native.Folded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Kept);
        await Assert.That(result.Circles.SequenceEqual(previous.Circles)).IsTrue();
        await Assert.That(result.FoldedConstraints.SequenceEqual(new[] { new SketchConstraintRef2d(SketchConstraintFamily2d.CurvePair, 0) }))
            .IsTrue();
    }

    /// <summary>Keeps either authored intersection across a gap edit and restores it after an impossible edit.</summary>
    [Test]
    [Arguments(1)]
    [Arguments(-1)]
    public async Task Should_keep_the_authored_branch_of_a_round_gap(int side)
    {
        var native = ReadCase(side > 0 ? "edit-round-gap-on-positive-branch" : "edit-round-gap-on-negative-branch");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 3 * side)), new(new(8, 0), true)];
        CurvePairConstraint2d[] gaps =
        [
            new(CurvePairConstraintKind.RoundDistance, new(SketchCurveKind2d.Circle, 0), new(SketchCurveKind2d.Circle, 1))
                { Value = 2 },
        ];
        var request = new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 2, true), new(1, 1) },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Radius, 1) { Value = 1 } },
            PointConstraints = new PointConstraint2d[] { new(PointConstraintKind.Distance, 1, 2) { Value = 5 } },
            CurvePairConstraints = gaps,
        };
        var previous = SketchConstraintSolver.Solve(request);
        var address = new SketchConstraintRef2d(SketchConstraintFamily2d.CurvePair, 0);
        var edited = SketchConstraintSolver.SolveAfterDimensionEdit(request, previous, [new(address, 3)]);
        gaps[0] = gaps[0] with { Value = 3 };
        var rejected = SketchConstraintSolver.SolveAfterDimensionEdit(request, edited, [new(address, 12)]);

        await Assert.That(native.Steps[0].Kept).IsTrue();
        await Assert.That(edited.Succeeded).IsTrue();
        await AssertPoint(edited.Points[1].Position, native.Steps[0].Points[0]);
        await Assert.That(Math.Sign(edited.Points[1].Position.Y)).IsEqualTo(side);

        await Assert.That(native.Steps[1].Kept).IsFalse();
        await Assert.That(rejected.Succeeded).IsFalse();
        await Assert.That(rejected.Points.SequenceEqual(edited.Points)).IsTrue();
        await Assert.That(rejected.Circles.SequenceEqual(edited.Circles)).IsTrue();
        await AssertPoint(rejected.Points[1].Position, native.Steps[1].Points[0]);
    }

    /// <summary>Changes the sweep sign directly and publishes the correctly oriented arc span.</summary>
    [Test]
    public async Task Should_reverse_a_signed_arc_sweep_in_one_edit()
    {
        var native = ReadCase("signed-sweep-reverses-in-one-edit").Steps.Single();
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 0), true), new(new(0, 5))];
        SketchArc2d[] arcs = [new(0, 1, 2)];
        ArcConstraint2d[] constraints = [new(ArcConstraintKind.Sweep, 0, Math.PI / 2)];
        var previous = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { Arcs = arcs, ArcConstraints = constraints });
        var result = SketchConstraintSolver.SolveAfterDimensionEdit(
            new SketchSolveRequest2d(points) { Arcs = arcs, ArcConstraints = constraints }, previous,
            [new(new(SketchConstraintFamily2d.Arc, 0), -Math.PI / 2)]);

        await Assert.That(result.Succeeded).IsEqualTo(native.Kept);
        await AssertPoint(result.Points[2].Position, native.Points[2]);
        await Assert.That(result.GetArcDimensions(0).Sweep).IsEqualTo(-Math.PI / 2).Within(1e-7);
        await Assert.That(result.DimensionContinuationSteps).IsEqualTo(0);
    }

    /// <summary>Rejects a relational address that has no editable driving value.</summary>
    [Test]
    public async Task Should_require_a_driving_dimension_as_the_edit_target()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0))];
        PointConstraint2d[] relations = [new(PointConstraintKind.Horizontal, 0, 1)];
        var previous = SketchConstraintSolver.Solve(points, relations);
        await Assert.That(() => SketchConstraintSolver.SolveAfterDimensionEdit(
            new SketchSolveRequest2d(points) { PointConstraints = relations }, previous,
            [new(new(SketchConstraintFamily2d.Point, 0), 3)])).Throws<ArgumentException>();
    }

    /// <summary>Reaches the dimensions of a linkage by stepping from its solved layout and preserving both triangle turns.</summary>
    [Test]
    public async Task Should_continue_a_large_linkage_edit()
    {
        var native = ReadCase("linkage-dimension-continuation").Steps.Single();
        SketchPoint2d[] points =
        [
            new(new(0, 0), true), new(new(40, 0)), new(new(18, 30)), new(new(8, 55)), new(new(52, 48)), new(new(30, 80)),
        ];
        (int First, int Second)[] pairs = [(0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5)];
        double[] values = [54, 59, 72, 31, 78, 76, 33, 61, 82];
        var dimensions = pairs.Select(pair => new PointConstraint2d(PointConstraintKind.Distance, pair.First, pair.Second)
        {
            Value = points[pair.First].Position.DistanceTo(points[pair.Second].Position),
        }).ToArray();
        SketchSegment2d[] segments = [new(0, 1)];
        SegmentConstraint2d[] align = [new(SegmentConstraintKind.Horizontal, 0)];
        var previous = SketchConstraintSolver.Solve(points, segments, dimensions, align);
        var edits = values.Select((value, index) => new SketchDimensionEdit2d(new(SketchConstraintFamily2d.Point, index), value)).ToArray();
        var result = SketchConstraintSolver.SolveAfterDimensionEdit(new SketchSolveRequest2d(points)
        {
            Segments = segments, PointConstraints = dimensions, SegmentConstraints = align,
        }, previous, edits);

        await Assert.That(native.DirectSucceeded).IsFalse();
        await Assert.That(result.Succeeded).IsEqualTo(native.Kept);
        await Assert.That(result.DimensionContinuationSteps).IsGreaterThan(0);
        for (var index = 0; index < pairs.Length; index++)
        {
            var (first, second) = pairs[index];
            var actual = result.Points[first].Position.DistanceTo(result.Points[second].Position);
            await Assert.That(actual).IsEqualTo(values[index]).Within(1e-7);
        }

        foreach (var first in new[] { 0, 3 })
        {
            var origin = result.Points[first].Position;
            var turn = result.Points[first + 1].Position.OffsetFrom(origin).Cross(result.Points[first + 2].Position.OffsetFrom(origin));
            var nativeOrigin = new Point2d(native.Points[first][0], native.Points[first][1]);
            var nativeTurn = new Point2d(native.Points[first + 1][0], native.Points[first + 1][1]).OffsetFrom(nativeOrigin)
                .Cross(new Point2d(native.Points[first + 2][0], native.Points[first + 2][1]).OffsetFrom(nativeOrigin));
            await Assert.That(Math.Sign(turn)).IsEqualTo(Math.Sign(nativeTurn));
        }
    }

    /// <summary>Edits twenty-four driving lengths in one component and matches the native chain coordinates.</summary>
    [Test]
    public async Task Should_edit_all_lengths_in_one_connected_chain()
    {
        const int LengthCount = 24;
        var native = ReadCase("edit-every-length-in-a-connected-chain").Steps.Single();
        var points = Enumerable.Range(0, LengthCount + 1).Select(index => new SketchPoint2d(new(3 * index, 0), index == 0)).ToArray();
        var segments = Enumerable.Range(0, LengthCount).Select(index => new SketchSegment2d(index, index + 1)).ToArray();
        var constraints = segments.SelectMany((_, index) => new[]
        {
            new SegmentConstraint2d(SegmentConstraintKind.Horizontal, index),
            new SegmentConstraint2d(SegmentConstraintKind.Length, index) { Value = 3 },
        }).ToArray();
        var edits = Enumerable.Range(0, LengthCount).Select(index =>
            new SketchDimensionEdit2d(new(SketchConstraintFamily2d.Segment, 2 * index + 1), 3 + 0.0625 * (index + 1))).ToArray();
        var request = new SketchSolveRequest2d(points) { Segments = segments, SegmentConstraints = constraints };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterDimensionEdit(request, before, edits);

        await Assert.That(native.Kept).IsTrue();
        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
        for (var index = 0; index < points.Length; index++)
            await AssertPoint(result.Points[index].Position, native.Points[index]);
    }

    private static async Task AssertPoint(Point2d actual, double[] expected)
    {
        await Assert.That(actual.X).IsEqualTo(expected[0]).Within(1e-7);
        await Assert.That(actual.Y).IsEqualTo(expected[1]).Within(1e-7);
    }

    private static NativeCase ReadCase(string name)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "dimension_edits.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeReference>(input, JsonSerializerOptions.Web);
        if (reference?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
            throw new InvalidDataException("The dimension edit reference must match the SolidCraft pin.");

        return reference.Cases.Single(record => record.Name == name);
    }

    private sealed record NativeStep(bool Kept, bool Folded, bool DirectSucceeded, double[][] Points, double[] Radii);
    private sealed record NativeCase(string Name, NativeStep[] Steps);
    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
