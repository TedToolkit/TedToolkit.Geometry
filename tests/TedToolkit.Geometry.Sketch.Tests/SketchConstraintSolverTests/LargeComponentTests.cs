using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class LargeComponentTests
{
    private static readonly Point2d[] Layout = [new(0, 0), new(40, 0), new(18, 30), new(8, 55), new(52, 48), new(30, 80)];
    private static readonly (int First, int Second)[] Pairs = [(0, 1), (1, 2), (2, 0), (3, 4), (4, 5), (5, 3), (0, 3), (1, 4), (2, 5)];

    [Test]
    [Arguments(40)]
    [Arguments(80)]
    public async Task Should_keep_the_original_branch_when_editing_the_end_of_a_large_linkage(int count)
    {
        var native = NativeCase.Read($"small-edit-{count}");
        var (points, segments, lines, distances) = Linkage(count);
        var request = new SketchSolveRequest2d(points) { Segments = segments, SegmentConstraints = lines, PointConstraints = distances };
        var before = SketchConstraintSolver.Solve(request);
        var edits = new SketchDimensionEdit2d[Pairs.Length];
        for (var index = 0; index < edits.Length; index++)
        {
            var dimension = distances.Length - edits.Length + index;
            edits[index] = new(new(SketchConstraintFamily2d.Point, dimension), distances[dimension].Value * 1.02);
        }
        var result = SketchConstraintSolver.SolveAfterDimensionEdit(request, before, edits);

        await Assert.That(before.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.FoldedConstraints.IsEmpty).IsEqualTo(native.Kept);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.Degrees);
        await Assert.That(result.PointDetermined.All(determined => determined)).IsTrue();
        await Assert.That(result.ExceededSolveBudget).IsFalse();
        for (var index = 0; index < Layout.Length; index++)
            await Assert.That(result.Points[result.Points.Length - Layout.Length + index].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-6);
        for (var index = 0; index < distances.Length; index++)
        {
            var (first, second) = (distances[index].First, distances[index].Second);
            var changed = index - (distances.Length - edits.Length);
            var target = changed >= 0 ? edits[changed].Value : distances[index].Value;
            await Assert.That(result.Points[first].Position.DistanceTo(result.Points[second].Position)).IsEqualTo(target).Within(1e-8);
        }
    }

    [Test]
    public async Task Should_roll_back_a_large_linkage_edit_that_cannot_keep_its_branch()
    {
        var native = NativeCase.Read("bounded-large-edit-20");
        var (points, segments, lines, distances) = Linkage(20);
        var request = new SketchSolveRequest2d(points) { Segments = segments, SegmentConstraints = lines, PointConstraints = distances };
        var before = SketchConstraintSolver.Solve(request);
        double[] targets = [54, 59, 72, 31, 78, 76, 33, 61, 82];
        var edits = new SketchDimensionEdit2d[targets.Length];
        for (var index = 0; index < edits.Length; index++)
            edits[index] = new(new(SketchConstraintFamily2d.Point, distances.Length - edits.Length + index), targets[index]);
        var result = SketchConstraintSolver.SolveAfterDimensionEdit(request, before, edits);

        await Assert.That(before.Succeeded).IsTrue();
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.Points.SequenceEqual(before.Points)).IsEqualTo(native.Unchanged);
        await Assert.That(result.Segments.SequenceEqual(before.Segments)).IsTrue();
    }

    [Test]
    public async Task Should_solve_a_single_component_with_499_copies_and_a_movable_seed()
    {
        var native = NativeCase.Read("500-pattern-slots-with-a-movable-seed");
        var points = new SketchPoint2d[500];
        var patterns = new SketchPatternPoint2d[points.Length - 1];
        for (var index = 0; index < points.Length; index++)
        {
            var fixedPoint = index == points.Length - 1;
            points[index] = new(new(2 * index + (fixedPoint ? 8 : 5), fixedPoint ? 4 : 2), fixedPoint);
            if (index != 0)
                patterns[index - 1] = new(0, index) { Offset = new(2 * index, 0) };
        }
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PatternPoints = patterns });

        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.Degrees);
        await Assert.That(result.PointDetermined.All(determined => determined)).IsTrue();
        await Assert.That(result.Points[0].Position.DistanceTo(native.PointAt(0))).IsLessThan(1e-7);
        await Assert.That(result.Points[1].Position.DistanceTo(native.PointAt(1))).IsLessThan(1e-7);
        await Assert.That(result.Points[^1].Position.DistanceTo(native.PointAt(2))).IsLessThan(1e-7);
        for (var index = 1; index < points.Length; index++)
            await Assert.That((result.Points[index].Position.OffsetFrom(result.Points[0].Position) - patterns[index - 1].Offset).Length).IsLessThan(1e-8);
    }

    [Test]
    public async Task Should_keep_the_two_translational_freedoms_of_a_large_pattern()
    {
        var points = new SketchPoint2d[96];
        var relations = new SketchPatternPoint2d[points.Length - 1];
        for (var index = 1; index < points.Length; index++)
        {
            points[index] = new(new(2 * index, 0));
            relations[index - 1] = new(0, index) { Offset = new(2 * index, 0) };
        }
        var request = new SketchSolveRequest2d(points) { PatternPoints = relations };
        var before = SketchConstraintSolver.Solve(request);
        var moved = SketchConstraintSolver.MovePointTowards(request, before, new(0, new(3, 4)), 100);

        await Assert.That(before.DegreesOfFreedom).IsEqualTo(2);
        await Assert.That(before.PointDetermined.All(value => !value)).IsTrue();
        await Assert.That(moved.Succeeded).IsTrue();
        await Assert.That(moved.DegreesOfFreedom).IsEqualTo(2);
        await Assert.That(moved.Points[0].Position.DistanceTo(new(3, 4))).IsLessThan(1e-7);
        await Assert.That(moved.Points[^1].Position.DistanceTo(new(193, 4))).IsLessThan(1e-7);
    }

    [Test]
    [Arguments(2_000, true)]
    [Arguments(2_001, false)]
    public async Task Should_apply_the_coordinate_budget_to_one_connected_component(int freePoints, bool fits)
    {
        var points = new SketchPoint2d[freePoints + 1];
        var relations = new SketchPatternPoint2d[freePoints];
        for (var index = 0; index < freePoints; index++)
        {
            points[index] = new(new(index, 0));
            relations[index] = new(index, index + 1) { Offset = new(1, 0) };
        }
        points[^1] = new(new(freePoints, 1), true);
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points) { PatternPoints = relations });

        await Assert.That(result.Succeeded).IsEqualTo(fits);
        await Assert.That(result.ExceededSolveBudget).IsEqualTo(!fits);
        if (fits)
        {
            await Assert.That(result.DegreesOfFreedom).IsEqualTo(0);
            var largestResidual = 0d;
            foreach (var relation in relations)
            {
                var actual = result.Points[relation.Copy].Position.OffsetFrom(result.Points[relation.Seed].Position);
                var residual = actual - relation.Offset;
                largestResidual = Math.Max(largestResidual, Math.Max(Math.Abs(residual.X), Math.Abs(residual.Y)));
            }
            await Assert.That(largestResidual).IsLessThanOrEqualTo(1e-9);
            await Assert.That(result.Points[0].Position.Y).IsEqualTo(1d).Within(freePoints * 1e-9);
        }
        else
            await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
    }

    private static (SketchPoint2d[] Points, SketchSegment2d[] Segments, SegmentConstraint2d[] Lines, PointConstraint2d[] Distances) Linkage(int count)
    {
        var points = new SketchPoint2d[Layout.Length * count];
        var segments = new SketchSegment2d[count];
        var lines = new SegmentConstraint2d[count];
        var distances = new List<PointConstraint2d>();
        for (var frame = 0; frame < count; frame++)
        {
            var first = frame * Layout.Length;
            for (var index = 0; index < Layout.Length; index++)
                points[first + index] = new(new(Layout[index].X + frame * 60, Layout[index].Y), IsFixed: first + index == 0);
            segments[frame] = new(first, first + 1);
            lines[frame] = new(SegmentConstraintKind.Horizontal, frame);
            if (frame > 0)
            {
                Add(first - Layout.Length + 1, first);
                Add(first - Layout.Length + 4, first + 3);
            }
            foreach (var (a, b) in Pairs)
                Add(first + a, first + b);
        }
        return (points, segments, lines, distances.ToArray());

        void Add(int a, int b) => distances.Add(new(PointConstraintKind.Distance, a, b) { Value = points[a].Position.DistanceTo(points[b].Position) });
    }

    private sealed record NativeCase(string Name, bool Succeeded, bool Kept, bool Unchanged, int Degrees, double[][] Points)
    {
        internal static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "large_components.solidcraft.json");
            using var input = File.OpenRead(path);
            var run = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
            if (run?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The large component fixture must match the SolidCraft pin.");
            return run.Cases.Single(observation => observation.Name == name);
        }

        internal Point2d PointAt(int index) => new(Points[index][0], Points[index][1]);
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
}
