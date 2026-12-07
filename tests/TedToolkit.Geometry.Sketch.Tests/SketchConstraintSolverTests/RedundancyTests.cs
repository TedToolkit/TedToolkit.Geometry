using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class RedundancyTests
{
    /// <summary>Names the exact tie that closes a loop after the earlier ties determine both coordinates.</summary>
    [Test]
    public async Task Should_report_the_constraint_that_closes_an_equality_loop()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(0, 0)), new(new(0, 0))];
        var result = SketchConstraintSolver.Solve(points,
            [new(PointConstraintKind.Coincident, 0, 1), new(PointConstraintKind.Coincident, 1, 2),
                new(PointConstraintKind.Coincident, 2, 0)]);

        await MatchReference("closing-equality-loop", result);
    }

    /// <summary>Attributes the repeated horizontal relation to the later constraint in either authored order.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_report_dependence_in_the_authored_order(bool segmentFirst)
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0))];
        SketchConstraintRef2d[] order = segmentFirst
            ? [new(SketchConstraintFamily2d.Segment, 0), new(SketchConstraintFamily2d.Point, 0)]
            : [];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            PointConstraints = new PointConstraint2d[] { new(PointConstraintKind.Horizontal, 0, 1) },
            SegmentConstraints = new SegmentConstraint2d[] { new(SegmentConstraintKind.Horizontal, 0) },
            ConstraintOrder = order,
        });

        await MatchReference(segmentFirst ? "segment-first" : "point-first", result);
    }

    /// <summary>Keeps a multirow constraint active when one row contributes an independent direction.</summary>
    [Test]
    public async Task Should_keep_a_partly_independent_coincidence_constraint()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(0, 0))];
        var result = SketchConstraintSolver.Solve(points,
            [new(PointConstraintKind.Horizontal, 0, 1), new(PointConstraintKind.Coincident, 0, 1),
                new(PointConstraintKind.Vertical, 0, 1)]);

        await MatchReference("one-row-of-coincidence-adds-rank", result);
    }

    /// <summary>Reports redundant radius and diameter rows after reconstructing the eliminated scalar variables.</summary>
    [Test]
    public async Task Should_report_redundant_dimensions_in_a_shared_radius_group()
    {
        SketchPoint2d[] points = [new(new(0, 0), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 3), new(0, 2) },
            CircleConstraints = new CircleConstraint2d[]
            {
                new(CircleConstraintKind.Radius, 0) { Value = 4 },
                new(CircleConstraintKind.Diameter, 0) { Value = 8 },
                new(CircleConstraintKind.EqualRadius, 0, 1),
                new(CircleConstraintKind.Radius, 1) { Value = 4 },
            },
        });

        await MatchReference("dependent-radius-and-diameter-rows", result);
    }

    /// <summary>Reports when a point distance already fixes a segment's authored length.</summary>
    [Test]
    public async Task Should_report_dependent_nonlinear_lengths()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 4))];
        var result = SketchConstraintSolver.Solve(points, [new(0, 1)],
            [new(PointConstraintKind.Distance, 0, 1) { Value = 5 }],
            [new(SegmentConstraintKind.Length, 0) { Value = 5 }]);

        await MatchReference("dependent-nonlinear-length-rows", result);
    }

    /// <summary>Uses the lifted semicircle Jacobian so the driving radius precedes a redundant alignment.</summary>
    [Test]
    public async Task Should_report_dependence_after_lifting_a_semicircle()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(0, 0)), new(new(10, 0), true), new(new(-10, 0), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Arcs = new SketchArc2d[] { new(1, 2, 3) },
            ArcConstraints = new ArcConstraint2d[] { new(ArcConstraintKind.Radius, 0, 10) },
            PointConstraints = new PointConstraint2d[] { new(PointConstraintKind.Horizontal, 1, 2) },
            ConstraintOrder = new SketchConstraintRef2d[]
            {
                new(SketchConstraintFamily2d.Arc, 0), new(SketchConstraintFamily2d.Point, 0),
            },
        });

        await MatchReference("half-circle-dimension-precedes-alignment", result);
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
    }

    /// <summary>Checks a small independent component beside one that exceeds the redundancy analysis budget.</summary>
    [Test]
    public async Task Should_keep_redundancy_reports_for_components_within_the_budget()
    {
        const int Chain = 201;
        var points = new SketchPoint2d[Chain + 2];
        points[0] = new(new(0, 0), true);
        points[^1] = new(new(4, 0));
        var constraints = new PointConstraint2d[Chain + 2];
        for (var index = 0; index < Chain; index++)
            constraints[index] = new(PointConstraintKind.Coincident, index, index + 1);

        constraints[Chain] = new(PointConstraintKind.Coincident, Chain, 0);
        constraints[Chain + 1] = new(PointConstraintKind.Horizontal, 0, Chain + 1);
        var result = SketchConstraintSolver.Solve(points, [new(0, Chain + 1)], constraints,
            [new(SegmentConstraintKind.Horizontal, 0)]);

        await MatchReference("large-component-skips-only-its-own-redundancy", result);
        await Assert.That(result.ExceededSolveBudget).IsFalse();
    }

    /// <summary>Requires a complete, unique sequence when a custom order is supplied.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reject_incomplete_or_repeated_constraint_addresses(bool repeat)
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0))];
        var first = new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0);
        SketchConstraintRef2d[] order = repeat ? [first, first] : [first];
        await Assert.That(() => SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            PointConstraints = new PointConstraint2d[]
            {
                new(PointConstraintKind.Horizontal, 0, 1),
                new(PointConstraintKind.DistanceX, 0, 1) { Value = 4 },
            },
            ConstraintOrder = order,
        })).Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Leaves redundancy empty when the request fails and returns authored geometry.</summary>
    [Test]
    public async Task Should_omit_redundancy_when_a_component_fails()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0)), new(new(1, 0), true)];
        var result = SketchConstraintSolver.Solve(points,
            [new(PointConstraintKind.Horizontal, 0, 1), new(PointConstraintKind.Horizontal, 0, 1),
                new(PointConstraintKind.Coincident, 0, 2)]);

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.RedundantConstraints.IsEmpty).IsTrue();
        await Assert.That(result.FailingConstraints.Length).IsEqualTo(1);
    }

    private static async Task MatchReference(string name, SketchSolveResult2d result)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "solver_redundancy.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<SketchConstraintFamily2d>());
        var reference = JsonSerializer.Deserialize<NativeReference>(input, options)
            ?? throw new InvalidDataException("The native redundancy reference is empty.");
        var native = reference.Cases.Single(record => record.Name == name);

        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.DegreesOfFreedom).Because(name);
        await Assert.That(result.RedundantConstraints.SequenceEqual(native.Redundant)).IsTrue()
            .Because($"{name}. Actual owners: {string.Join(", ", result.RedundantConstraints)}.");
    }

    private sealed record NativeCase(string Name, int DegreesOfFreedom, SketchConstraintRef2d[] Redundant);

    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
