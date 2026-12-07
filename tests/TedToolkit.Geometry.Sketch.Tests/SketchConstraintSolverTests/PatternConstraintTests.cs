using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class PatternConstraintTests
{
    private static readonly SketchPatternAlignment2d Center = SketchPatternAlignment2d.Center;

    [Test]
    [Arguments("full-turn-omits-duplicate", 4, 360, false)]
    [Arguments("partial-centered-reversed", 5, 120, true)]
    [Arguments("largest-fixed-seed-pattern", 500, 360, false)]
    public async Task Should_solve_circular_positions_in_solidcraft_slot_order(string name, int count, int degrees, bool centered)
    {
        var native = NativeCase.Read(name);
        var placements = SketchPatterns2d.Circular(0, count, degrees * Math.PI / 180,
            centered ? Center : SketchPatternAlignment2d.Right, reversed: centered);
        var points = new SketchPoint2d[count + 1];
        points[0] = new(new(1, 2), true);
        points[1] = new(new(4, 2), true);
        var relations = new SketchPatternPoint2d[placements.Length];
        for (var index = 0; index < placements.Length; index++)
        {
            await Assert.That(placements[index].FirstIndex).IsEqualTo(index + 1);
            await Assert.That(placements[index].SecondIndex).IsEqualTo(0);
            relations[index] = placements[index].BindPoint(1, index + 2);
        }

        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PatternPoints = relations });

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(relations.Length).IsEqualTo(native.Count);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
        if (count == 500)
        {
            await Assert.That(result.Points[2].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-7);
            await Assert.That(result.Points[^1].Position.DistanceTo(native.PointAt(1))).IsLessThan(1e-7);
            return;
        }

        await AssertPoints(result, native, 2);
    }

    [Test]
    public async Task Should_reorient_both_rows_with_a_live_segment()
    {
        var native = NativeCase.Read("perpendicular-rows-follow-a-rotating-line");
        var placements = SketchPatterns2d.Rectangular(SketchPatternRow2d.FromCountAndSpacing(2, 8), new(default, 0),
            SketchPatternRow2d.FromCountAndSpacing(2, 5));
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(-4, 3), true), new(new(2, 1), true), new(new(-2, 4)), new(new(6.8, 7.4)), new(new(2.8, 10.4))];
        var relations = placements.Select((slot, index) => slot.BindPoint(2, index + 3)).ToArray();

        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { Segments = [new(0, 1)], PatternPoints = relations });

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await AssertPoints(result, native, 3);
    }

    [Test]
    public async Task Should_apply_evaluated_rows_and_equal_circle_radii()
    {
        var native = NativeCase.Read("evaluated-rows-and-circle-radius");
        var first = SketchPatternRow2d.FromSpacingAndExtent(3, 10, Center, reversed: true, copyAtEnd: true);
        var second = SketchPatternRow2d.FromGapList(5, [2, 4], Center);
        var placements = SketchPatterns2d.Rectangular(first, new(new(0, 1)), second, new(new Vector2d(1, 0)));
        var points = new SketchPoint2d[placements.Length + 1];
        points[0] = new(new(5, 5), true);
        var circles = new SketchCircle2d[points.Length];
        circles[0] = new(0, 3, IsFixed: true);
        var radii = new CurvePairConstraint2d[placements.Length];
        for (var index = 0; index < radii.Length; index++)
        {
            var copy = index + 1;
            circles[copy] = new(copy, 9);
            radii[index] = new(CurvePairConstraintKind.EqualRadius, new(SketchCurveKind2d.Circle, 0), new(SketchCurveKind2d.Circle, copy));
        }

        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = circles,
            PatternPoints = placements.Select((slot, index) => slot.BindPoint(0, index + 1)).ToArray(),
            CurvePairConstraints = radii,
        });

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(placements.Length).IsEqualTo(native.Count);
        await AssertPoints(result, native, 1);
        foreach (var circle in result.Circles)
            await Assert.That(circle.Radius).IsEqualTo(native.Radius).Within(1e-7);
    }

    [Test]
    public async Task Should_move_a_reference_segment_when_its_copy_is_fixed()
    {
        var native = NativeCase.Read("fixed-copy-drives-a-live-direction");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 4)), new(new(0, 5), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1)],
            SegmentConstraints = [new(SegmentConstraintKind.Length, 0) { Value = 5 }],
            PatternPoints = [new(0, 2) { FirstDirection = new(0, new(5, 0)) }],
        });

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points[1].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-7);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
    }

    [Test]
    public async Task Should_move_a_center_when_its_seed_and_copy_are_fixed()
    {
        var native = NativeCase.Read("fixed-copy-drives-the-center");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 1), true), new(new(2, 0))];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            PatternPoints = [new(0, 1) { Center = 2, Angle = Math.PI / 2 }],
        });

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points[2].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-7);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
    }

    [Test]
    public async Task Should_diagnose_an_impossible_fixed_pattern()
    {
        var native = NativeCase.Read("incompatible-fixed-pattern");
        var address = new SketchConstraintRef2d(SketchConstraintFamily2d.PatternPoint, 0);
        SketchPoint2d[] points = [new(new(1, 3), true), new(new(5, 3), true)];
        SketchPatternPoint2d[] relations = [new(0, 1) { Offset = new(5, 0) }];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PatternPoints = relations });
        var residual = SketchConstraintSolver.GetConstraintResidual(new SketchSolveRequest2d(points) { PatternPoints = relations }, address);

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.FailingConstraints.Single()).IsEqualTo(address);
        await AssertPoints(result, native, 0);
        await Assert.That(residual).IsEqualTo(1d);
    }

    [Test]
    public async Task Should_reposition_a_copy_after_a_seed_dimension_changes()
    {
        var native = NativeCase.Read("seed-dimension-repositions-the-copy");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0)), new(new(0, 4))];
        PointConstraint2d[] dimensions = [new(PointConstraintKind.Horizontal, 0, 1), new(PointConstraintKind.DistanceX, 0, 1) { Value = 4 }];
        SketchPatternPoint2d[] relations = [SketchPatterns2d.Circular(0, 2, Math.PI / 2)[0].BindPoint(1, 2)];
        var previous = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PointConstraints = dimensions, PatternPoints = relations });
        var result = SketchConstraintSolver.SolveAfterDimensionEdit(
            new SketchSolveRequest2d(points) { PointConstraints = dimensions, PatternPoints = relations },
            previous, [new(new(SketchConstraintFamily2d.Point, 1), 9)]);

        await Assert.That(previous.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await AssertPoints(result, native, 1);
    }

    [Test]
    public async Task Should_bind_two_explicit_segment_axes_and_keep_signed_uniform_distances()
    {
        var first = SketchPatternRow2d.FromCountAndExtent(2, 4, SketchPatternAlignment2d.Left);
        var second = SketchPatternRow2d.FromCountAndSpacing(2, -3, reversed: true);
        var placements = SketchPatterns2d.Rectangular(first, new(default, 0), second, new SketchPatternAxis2d(default, 1));
        SketchPoint2d[] points =
        [new(new(1, 2), true), new(new(2, 2), true), new(new(1, 4), true), new(new(0, 0))];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1), new(0, 2)], PatternPoints = [placements[^1].BindPoint(0, 3)],
        });

        await Assert.That(result.Succeeded).IsTrue();
        await Assert.That(result.Points[3].Position.DistanceTo(new(-3, 5))).IsLessThan(1e-7);
    }

    private static async Task AssertPoints(SketchSolveResult2d result, NativeCase native, int start)
    {
        for (var index = 0; index < native.Points.Length; index++)
            await Assert.That(result.Points[start + index].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-7);
    }

    private sealed record NativeCase(string Name, bool Succeeded, double[][] Points, int Count, double Radius)
    {
        internal static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "pattern_constraints.solidcraft.json");
            using var input = File.OpenRead(path);
            var reference = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
            if (reference?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The pattern constraint reference must match the SolidCraft pin.");

            return reference.Cases.Single(observation => observation.Name == name);
        }

        internal Point2d PointAt(int index) => new(Points[index][0], Points[index][1]);
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
}
