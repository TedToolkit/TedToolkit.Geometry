using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class ConflictDiagnosticsTests
{
    /// <summary>Attributes violated dimensions in independent fixed and nonlinear components.</summary>
    [Test]
    public async Task Should_report_failed_residuals_across_components()
    {
        SketchPoint2d[] points =
        [
            new(new(0, 0), true), new(new(3, 1)), new(new(3, 2)), new(new(10, 0), true),
            new(new(0, 10), true), new(new(4, 10), true),
            new(new(0, 20), true), new(new(3, 20), true), new(new(0, 23), true),
        ];
        PointConstraint2d[] pointConstraints =
        [
            new(PointConstraintKind.DistanceX, 0, 1) { Value = 5 },
            new(PointConstraintKind.DistanceX, 0, 2) { Value = 4 },
            new(PointConstraintKind.DistanceX, 3, 2) { Value = 3 },
        ];

        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            PointConstraints = pointConstraints,
            Segments = new SketchSegment2d[] { new(4, 5) },
            SegmentConstraints = new SegmentConstraint2d[] { new(SegmentConstraintKind.Length, 0) { Value = 5 } },
            Arcs = new SketchArc2d[] { new(6, 7, 8) },
            ArcConstraints = new ArcConstraint2d[] { new(ArcConstraintKind.Radius, 0, 4) },
        });

        await MatchReference("failed-residuals-in-independent-components", points, result);
    }

    /// <summary>Names the equality path between incompatible fixed points and excludes its free branch.</summary>
    [Test]
    public async Task Should_report_a_path_between_conflicting_fixed_positions()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 1)), new(new(10, 2), true), new(new(7, 1))];
        var result = SketchConstraintSolver.Solve(points,
            [new(PointConstraintKind.Coincident, 0, 1), new(PointConstraintKind.Coincident, 1, 2),
                new(PointConstraintKind.Coincident, 1, 3)]);

        await MatchReference("fixed-anchors-with-an-unrelated-equality-branch", points, result);
    }

    /// <summary>Reports conflicts in independent nonlinear systems even when exact reduction fails.</summary>
    [Test]
    public async Task Should_keep_diagnosing_independent_systems_after_exact_conflicts()
    {
        SketchPoint2d[] points =
        [
            new(new(0, 0), true), new(new(10, 2), true), new(new(5, 1)),
            new(new(0, 10), true), new(new(4, 10), true), new(new(50, 10), true),
            new(new(0, 20), true), new(new(10, 20), true), new(new(3, 20)),
        ];
        SketchCircle2d[] circles = [new(5, 3, true), new(5, 5, true)];
        PointConstraint2d[] constraints =
        [
            new(PointConstraintKind.Coincident, 0, 2), new(PointConstraintKind.Coincident, 2, 1),
            new(PointConstraintKind.DistanceX, 6, 8) { Value = 4 }, new(PointConstraintKind.DistanceX, 7, 8) { Value = 3 },
        ];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = circles, PointConstraints = constraints, CircleConstraints = [new(CircleConstraintKind.EqualRadius, 0, 1)],
            Segments = [new(3, 4)], SegmentConstraints = [new(SegmentConstraintKind.Length, 0) { Value = 5 }],
        });

        await MatchReference("exact-conflicts-with-independent-nonlinear-failures", points, result);
        await Assert.That(result.Circles.SequenceEqual(circles)).IsTrue();
    }

    /// <summary>Keeps downstream equations out of the report when their representative point is arbitrary.</summary>
    [Test]
    public async Task Should_isolate_a_nonlinear_component_that_reads_inconsistent_reduced_coordinates()
    {
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(10, 2), true), new(new(2, 1)), new(new(10, 0), true), new(new(10, 4), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            PointConstraints =
            [
                new(PointConstraintKind.Vertical, 0, 1),
                new(PointConstraintKind.DistanceX, 1, 2) { Value = 2 },
                new(PointConstraintKind.DistanceX, 2, 3) { Value = 2 },
                new(PointConstraintKind.DistanceY, 3, 4) { Value = 6 },
            ],
        });

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.FailingConstraints.Select(address => address.Index).SequenceEqual(new[] { 0, 3 })).IsTrue();
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
    }

    /// <summary>Reports the inconsistent size dimensions without attributing a radius based on their average to a tangent.</summary>
    [Test]
    public async Task Should_exclude_a_tangent_that_reads_an_inconsistent_radius()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 0), true), new(new(2, 4), true)];
        SketchCircle2d[] circles = [new(2, 4)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1)], Circles = circles,
            CircleConstraints = [new(CircleConstraintKind.Radius, 0) { Value = 2 }, new(CircleConstraintKind.Diameter, 0) { Value = 12 }],
            CurvePairConstraints = [new(CurvePairConstraintKind.Tangent, new(SketchCurveKind2d.Segment, 0), new(SketchCurveKind2d.Circle, 0))],
            SegmentConstraints = [new(SegmentConstraintKind.Length, 0) { Value = 7 }],
        });

        SketchConstraintRef2d[] expected =
        [new(SketchConstraintFamily2d.Segment, 0), new(SketchConstraintFamily2d.Circle, 0), new(SketchConstraintFamily2d.Circle, 1)];
        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.FailingConstraints.SequenceEqual(expected)).IsTrue();
        await Assert.That(result.Circles.SequenceEqual(circles)).IsTrue();
    }

    /// <summary>Names equal-radius ties and a violated diameter in a separate scalar group.</summary>
    [Test]
    public async Task Should_report_locked_radius_conflicts_and_keep_authored_radii()
    {
        SketchPoint2d[] points = [new(new(0, 0), true)];
        SketchCircle2d[] circles = [new(0, 3, true), new(0, 4), new(0, 5, true), new(0, 2, true)];
        CircleConstraint2d[] constraints =
        [
            new(CircleConstraintKind.EqualRadius, 0, 1),
            new(CircleConstraintKind.EqualRadius, 1, 2),
            new(CircleConstraintKind.Diameter, 3) { Value = 6 },
        ];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = circles,
            CircleConstraints = constraints,
        });

        await MatchReference("radius-equality-path-and-locked-diameter", points, result);
        await Assert.That(result.Circles.SequenceEqual(circles)).IsTrue();
    }

    /// <summary>Reports the curve-pair relation that joins two incompatible fixed centers.</summary>
    [Test]
    public async Task Should_report_concentricity_on_incompatible_fixed_centers()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(5, 1), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 2), new(1, 3) },
            CurvePairConstraints = new CurvePairConstraint2d[]
            {
                new(CurvePairConstraintKind.Concentric, new(SketchCurveKind2d.Circle, 0), new(SketchCurveKind2d.Circle, 1)),
            },
        });

        await MatchReference("concentric-with-incompatible-fixed-centers", points, result);
    }

    /// <summary>Reports the angle whose typed zero length eliminates its direction.</summary>
    [Test]
    public async Task Should_report_an_angle_when_the_line_collapses()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0))];
        var result = SketchConstraintSolver.Solve(points, [new(0, 1)], [],
            [new(SegmentConstraintKind.Length, 0), new(SegmentConstraintKind.Angle, 0)]);

        await MatchReference("angle-of-a-line-collapsed-by-its-length", points, result);
    }

    /// <summary>Attributes a tangency whose radius is below the accepted nondegenerate geometry threshold.</summary>
    [Test]
    public async Task Should_report_tangency_to_a_collapsed_round_curve()
    {
        SketchPoint2d[] points =
        [
            new(new(-4, 0), true), new(new(4, 0), true),
            new(new(2, 1e-7), true), new(new(1, 1e-7)),
        ];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            PointConstraints = new PointConstraint2d[] { new(PointConstraintKind.Horizontal, 2, 3) },
            Segments = new SketchSegment2d[] { new(0, 1) },
            Circles = new SketchCircle2d[] { new(3, 1e-7) },
            CircleConstraints = new CircleConstraint2d[] { new(CircleConstraintKind.Radius, 0) { Value = 1e-7 } },
            CurvePairConstraints = new CurvePairConstraint2d[]
            {
                new(CurvePairConstraintKind.Tangent, new(SketchCurveKind2d.Segment, 0), new(SketchCurveKind2d.Circle, 0)),
            },
        });

        await MatchReference("collapsed-round-tangency", points, result);
    }

    /// <summary>Reports each authored relation once when both its residual rows are violated.</summary>
    [Test]
    public async Task Should_report_each_multirow_constraint_once()
    {
        SketchPoint2d[] points =
        [
            new(new(-4, 0), true), new(new(4, 0), true), new(new(1, -1), true),
            new(new(3, -2), true), new(new(1, 2), true), new(new(4, 3), true),
        ];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1), new(2, 3) },
            SegmentRelations = new SegmentRelation2d[] { new(SegmentRelationKind.Collinear, 0, 1) },
            PointCurveConstraints = new PointCurveConstraint2d[]
            {
                new(PointCurveConstraintKind.Symmetric, 4, new(SketchCurveKind2d.Segment, 0)) { OtherPoint = 5 },
            },
        });

        await MatchReference("multiple-residual-rows-have-one-owner", points, result);
    }

    /// <summary>Reports a fixed conflict beside a component that exceeds the managed row budget.</summary>
    [Test]
    public async Task Should_report_independent_conflicts_alongside_a_budget_failure()
    {
        const int FixedConflictIndex = 16_001;
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0)), new(new(2, 0), true)];
        var constraints = new PointConstraint2d[FixedConflictIndex + 1];
        Array.Fill(constraints, new(PointConstraintKind.DistanceX, 0, 1) { Value = 5 });
        constraints[FixedConflictIndex] = new(PointConstraintKind.DistanceX, 0, 2) { Value = 5 };

        var result = SketchConstraintSolver.Solve(points, constraints);

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.ExceededSolveBudget).IsTrue();
        await Assert.That(result.FailingConstraints.Length).IsEqualTo(1);
        await Assert.That(result.FailingConstraints[0])
            .IsEqualTo(new SketchConstraintRef2d(SketchConstraintFamily2d.Point, FixedConflictIndex));
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
    }

    private static async Task MatchReference(string name, SketchPoint2d[] original, SketchSolveResult2d result)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "solver_diagnostics.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<SketchConstraintFamily2d>());
        var reference = JsonSerializer.Deserialize<NativeReference>(input, options)
            ?? throw new InvalidDataException("The native diagnostics reference is empty.");
        var native = reference.Cases.Single(record => record.Name == name);

        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded).Because(name);
        await Assert.That(result.ExceededSolveBudget).IsFalse().Because(name);
        await Assert.That(result.Points.SequenceEqual(original)).IsEqualTo(native.OriginalPoints).Because(name);
        await Assert.That(result.FailingConstraints.SequenceEqual(native.Failing)).IsTrue()
            .Because($"{name}. Actual owners: {string.Join(", ", result.FailingConstraints)}.");
    }

    private sealed record NativeCase(string Name, bool Succeeded, bool OriginalPoints, SketchConstraintRef2d[] Failing);

    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
