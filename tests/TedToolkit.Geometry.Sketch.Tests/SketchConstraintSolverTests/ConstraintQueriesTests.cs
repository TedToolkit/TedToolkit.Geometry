using System.Collections.Immutable;
using System.Text.Json;
using System.Text.Json.Serialization;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class ConstraintQueriesTests
{
    /// <summary>Explains either constraint in a dependent pair regardless of which one was authored first.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_find_support_on_either_side_of_the_authored_order(bool selectEarlier)
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(4, 0))];
        var segment = new SketchConstraintRef2d(SketchConstraintFamily2d.Segment, 0);
        var point = new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0);
        var result = Inspect(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1) },
            PointConstraints = new PointConstraint2d[] { new(PointConstraintKind.Horizontal, 0, 1) },
            SegmentConstraints = new SegmentConstraint2d[] { new(SegmentConstraintKind.Horizontal, 0) },
            ConstraintOrder = new[] { segment, point },
        }, selectEarlier ? segment : point);

        await MatchReference(selectEarlier ? "earlier-constraint-has-later-support" : "later-constraint-has-earlier-support", result);
    }

    /// <summary>Returns each equality needed to determine the closing tie in a coincidence chain.</summary>
    [Test]
    public async Task Should_find_several_contributors_to_a_coincidence_constraint()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(0, 0)), new(new(0, 0))];
        var result = Inspect(new SketchSolveRequest2d(points)
        {
            PointConstraints = new PointConstraint2d[]
            {
                new(PointConstraintKind.Coincident, 0, 1),
                new(PointConstraintKind.Coincident, 1, 2),
                new(PointConstraintKind.Coincident, 2, 0),
            },
        }, new(SketchConstraintFamily2d.Point, 2));

        await MatchReference("coincidence-chain", result);
    }

    /// <summary>Measures the larger coincidence residual and leaves the partially implied constraint unexplained.</summary>
    [Test]
    public async Task Should_measure_a_multirow_constraint_at_the_authored_unsolved_pose()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(3, 4))];
        var result = Inspect(new SketchSolveRequest2d(points)
        {
            PointConstraints = new PointConstraint2d[]
            {
                new(PointConstraintKind.Horizontal, 0, 1),
                new(PointConstraintKind.Coincident, 0, 1),
            },
        }, new(SketchConstraintFamily2d.Point, 1));

        await MatchReference("unsolved-coincidence-with-a-free-row", result);
        await Assert.That(points[1].Position).IsEqualTo(new Point2d(3, 4));
    }

    /// <summary>Reports a supporting radius while measuring a conflicting diameter against the authored circle.</summary>
    [Test]
    public async Task Should_distinguish_geometric_dependence_from_a_conflicting_value()
    {
        SketchPoint2d[] points = [new(new(0, 0), true)];
        var result = Inspect(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 3) },
            CircleConstraints = new CircleConstraint2d[]
            {
                new(CircleConstraintKind.Radius, 0) { Value = 3 },
                new(CircleConstraintKind.Diameter, 0) { Value = 8 },
            },
        }, new(SketchConstraintFamily2d.Circle, 1));

        await MatchReference("dependent-but-inconsistent-diameter", result);
    }

    /// <summary>Finds the semicircle radius that determines its center alignment through the intrinsic arc row.</summary>
    [Test]
    public async Task Should_explain_dependence_at_a_semicircle_using_the_lifted_pose()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(0, 0)), new(new(10, 0), true), new(new(-10, 0), true)];
        var radius = new SketchConstraintRef2d(SketchConstraintFamily2d.Arc, 0);
        var alignment = new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0);
        var result = Inspect(new SketchSolveRequest2d(points)
        {
            Arcs = new SketchArc2d[] { new(1, 2, 3) },
            ArcConstraints = new ArcConstraint2d[] { new(ArcConstraintKind.Radius, 0, 10) },
            PointConstraints = new PointConstraint2d[] { new(PointConstraintKind.Horizontal, 1, 2) },
            ConstraintOrder = new[] { radius, alignment },
        }, alignment);

        await MatchReference("alignment-of-a-sized-half-circle", result);
    }

    /// <summary>Includes supporting-line tangency error when the contact direction alone happens to agree.</summary>
    [Test]
    public async Task Should_measure_tangency_when_its_declared_contact_is_off_the_circle()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(-4, 0), true), new(new(0, 4), true)];
        var circle = new SketchCurveRef2d(SketchCurveKind2d.Circle, 0);
        var result = Inspect(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(1, 0) },
            Circles = new SketchCircle2d[] { new(2, 3, true) },
            PointCurveConstraints = new PointCurveConstraint2d[] { new(PointCurveConstraintKind.OnCurve, 0, circle) },
            CurvePairConstraints = new CurvePairConstraint2d[]
            {
                new(CurvePairConstraintKind.Tangent, new(SketchCurveKind2d.Segment, 0), circle),
            },
        }, new(SketchConstraintFamily2d.CurvePair, 0));

        await MatchReference("false-tangent-contact", result);
    }

    /// <summary>Measures the constraint even when its component is too large for redundancy explanation.</summary>
    [Test]
    public async Task Should_measure_residuals_beyond_the_explanation_budget()
    {
        const int Chain = 201;
        var points = new SketchPoint2d[Chain + 1];
        points[0] = new(new(0, 0), true);
        var constraints = new PointConstraint2d[Chain + 1];
        for (var index = 0; index < Chain; index++)
            constraints[index] = new(PointConstraintKind.Coincident, index, index + 1);

        constraints[^1] = new(PointConstraintKind.Coincident, Chain, 0);
        var result = Inspect(new SketchSolveRequest2d(points) { PointConstraints = constraints },
            new(SketchConstraintFamily2d.Point, Chain));

        await MatchReference("oversized-component", result);
    }

    /// <summary>Reports no measurement or contributors for an unknown constraint address.</summary>
    [Test]
    public async Task Should_return_empty_information_for_an_unknown_constraint()
    {
        var result = Inspect(new SketchSolveRequest2d([]), new(SketchConstraintFamily2d.Point, 0));

        await MatchReference("unknown-constraint", result);
    }

    /// <summary>Observes cancellation before measuring or explaining a constraint.</summary>
    [Test]
    public async Task Should_cancel_an_inspection_before_binding_the_request()
    {
        var target = new SketchConstraintRef2d(SketchConstraintFamily2d.Point, 0);
        var cancellation = new CancellationToken(true);
        await Assert.That(() => SketchConstraintSolver.GetConstraintResidual(new SketchSolveRequest2d([]), target, cancellation))
            .Throws<OperationCanceledException>();
        await Assert.That(() => SketchConstraintSolver.FindDeterminingConstraints(new SketchSolveRequest2d([]), target, cancellation))
            .Throws<OperationCanceledException>();
    }

    private static ConstraintAnswers Inspect(SketchSolveRequest2d request, SketchConstraintRef2d target) =>
        new(SketchConstraintSolver.GetConstraintResidual(request, target), SketchConstraintSolver.FindDeterminingConstraints(request, target));

    private static async Task MatchReference(string name, ConstraintAnswers actual)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "solver_constraint_queries.solidcraft.json");
        using var input = File.OpenRead(path);
        var options = new JsonSerializerOptions(JsonSerializerOptions.Web);
        options.Converters.Add(new JsonStringEnumConverter<SketchConstraintFamily2d>());
        var reference = JsonSerializer.Deserialize<NativeReference>(input, options)
            ?? throw new InvalidDataException("The native constraint queries reference is empty.");
        var expected = reference.Cases.Single(record => record.Name == name);

        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(actual.Residual.HasValue).IsEqualTo(expected.Residual.HasValue).Because(name);
        if (expected.Residual is { } residual)
            await Assert.That(actual.Residual.GetValueOrDefault()).IsEqualTo(residual).Within(1e-7).Because(name);

        await Assert.That(actual.Determining.SequenceEqual(expected.Determining)).IsTrue()
            .Because($"{name}. Actual owners: {string.Join(", ", actual.Determining)}.");
    }

    private readonly record struct ConstraintAnswers(double? Residual, ImmutableArray<SketchConstraintRef2d> Determining);

    private sealed record NativeCase(string Name, double? Residual, SketchConstraintRef2d[] Determining);

    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
