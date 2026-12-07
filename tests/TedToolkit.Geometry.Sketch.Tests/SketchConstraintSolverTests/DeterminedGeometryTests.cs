using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class DeterminedGeometryTests
{
    /// <summary>Reports determined entities from anchors and exact equality groups without nonlinear solving.</summary>
    [Test]
    public async Task Should_report_exactly_determined_points_and_radii()
    {
        SketchPoint2d[] points =
        [
            new(new(0, 0), true), new(new(2, 1)), new(new(4, 0), true), new(new(5, 0)), new(new(20, 3)),
        ];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(1, 2), new(2, 3) },
            Circles = new SketchCircle2d[] { new(0, 2), new(0, 3), new(4, 4), new(0, 4) },
            PointConstraints = new PointConstraint2d[]
            {
                new(PointConstraintKind.Coincident, 0, 1),
                new(PointConstraintKind.Horizontal, 0, 3),
            },
            CircleConstraints = new CircleConstraint2d[]
            {
                new(CircleConstraintKind.EqualRadius, 0, 1),
                new(CircleConstraintKind.Radius, 0) { Value = 5 },
                new(CircleConstraintKind.Radius, 2) { Value = 4 },
            },
        });

        await MatchReference("exact-point-and-radius-groups", result);
        await Assert.That(result.RadiusDetermined.SequenceEqual(new[] { true, true, true, false })).IsTrue();
    }

    /// <summary>Counts anchored points as determined and leaves the endpoints of a floating segment free.</summary>
    [Test]
    public async Task Should_distinguish_partially_constrained_points_from_anchored_points()
    {
        SketchPoint2d[] points =
        [
            new(new(0, 0), true), new(new(8, 2)), new(new(5, 0)), new(new(10, 0)), new(new(13, 4)),
        ];
        var result = SketchConstraintSolver.Solve(points, [new(3, 4), new(0, 2)],
            [new(PointConstraintKind.DistanceX, 0, 1) { Value = 8 },
                new(PointConstraintKind.DistanceX, 0, 2) { Value = 5 }, new(PointConstraintKind.Horizontal, 0, 2)],
            [new(SegmentConstraintKind.Length, 0) { Value = 5 }]);

        await MatchReference("independent-partial-and-floating-variables", result);
    }

    /// <summary>Reports a radius fixed by point incidence and keeps the other circle's radius free.</summary>
    [Test]
    public async Task Should_report_nonlinearly_determined_radii()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(0, 5), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Circles = new SketchCircle2d[] { new(0, 2), new(0, 3) },
            PointCurveConstraints = new PointCurveConstraint2d[]
            {
                new(PointCurveConstraintKind.OnCurve, 1, new(SketchCurveKind2d.Circle, 0)),
            },
        });

        await MatchReference("a-fixed-point-determines-a-circle-radius", result);
        await Assert.That(result.RadiusDetermined.SequenceEqual(new[] { true, false })).IsTrue();
    }

    /// <summary>Uses the lifted rank of a semicircle while preserving its actual center.</summary>
    [Test]
    public async Task Should_report_a_half_circle_as_determined_without_moving_its_center()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(0, 0)), new(new(10, 0), true), new(new(-10, 0), true)];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Arcs = new SketchArc2d[] { new(1, 2, 3) },
            ArcConstraints = new ArcConstraint2d[] { new(ArcConstraintKind.Radius, 0, 10) },
        });

        await MatchReference("lifted-rank-determines-a-half-circle", result);
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
    }

    /// <summary>Reports the point attached to a moving line as free even at the distance's turning point.</summary>
    [Test]
    [Arguments("point-free-at-a-distance-turning-point", 10d, 0d)]
    [Arguments("point-free-away-from-a-distance-turning-point", 8d, 6d)]
    public async Task Should_confirm_determination_at_a_nearby_pose(string nativeCase, double x, double y)
    {
        SketchPoint2d[] points =
        [
            new(new(0, 0), true), new(new(x, -5)), new(new(x, 5)), new(new(x, y)),
            new(new(0, 0)), new(new(20, 0)), new(new(x + 4, 0)),
        ];
        var result = SketchConstraintSolver.Solve(new SketchSolveRequest2d(points)
        {
            Segments = new SketchSegment2d[] { new(1, 2), new(4, 5) },
            PointConstraints = new PointConstraint2d[]
            {
                new(PointConstraintKind.Coincident, 4, 0),
                new(PointConstraintKind.Distance, 0, 3) { Value = 10 },
            },
            SegmentConstraints = new SegmentConstraint2d[]
            {
                new(SegmentConstraintKind.Horizontal, 1),
                new(SegmentConstraintKind.Vertical, 0),
            },
            PointCurveConstraints = new PointCurveConstraint2d[]
            {
                new(PointCurveConstraintKind.OnCurve, 3, new(SketchCurveKind2d.Segment, 0)),
                new(PointCurveConstraintKind.OnCurve, 6, new(SketchCurveKind2d.Segment, 1)),
                new(PointCurveConstraintKind.LineDistance, 6, new(SketchCurveKind2d.Segment, 0)) { Value = 4 },
            },
        });

        await MatchReference(nativeCase, result);
        await Assert.That(result.Points.SequenceEqual(points)).IsTrue();
    }

    /// <summary>Publishes determination flags only for the successfully solved pose.</summary>
    [Test]
    public async Task Should_omit_determination_flags_when_solving_fails()
    {
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(1, 2), true)];
        var result = SketchConstraintSolver.Solve(points, [new(PointConstraintKind.Coincident, 0, 1)]);

        await Assert.That(result.Succeeded).IsFalse();
        await Assert.That(result.PointDetermined.IsEmpty && result.SegmentDetermined.IsEmpty &&
            result.RadiusDetermined.IsEmpty && result.CircleDetermined.IsEmpty && result.ArcDetermined.IsEmpty).IsTrue();
    }

    private static async Task MatchReference(string name, SketchSolveResult2d result)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "solver_determination.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeReference>(input, JsonSerializerOptions.Web)
            ?? throw new InvalidDataException("The native determination reference is empty.");
        var native = reference.Cases.Single(record => record.Name == name);
        var curveFlags = result.SegmentDetermined.Concat(result.CircleDetermined).Concat(result.ArcDetermined);

        await Assert.That(reference.Commit).IsEqualTo("13a6beea21ffc0b256c746c4d794a2e9fa572c89");
        await Assert.That(result.DegreesOfFreedom).IsEqualTo(native.DegreesOfFreedom).Because(name);
        await Assert.That(result.PointDetermined.SequenceEqual(native.Points)).IsTrue()
            .Because($"{name}. Point flags were {string.Join(", ", result.PointDetermined)}.");
        await Assert.That(curveFlags.SequenceEqual(native.Curves)).IsTrue()
            .Because($"{name}. Curve flags were {string.Join(", ", curveFlags)}.");
    }

    private sealed record NativeCase(string Name, int DegreesOfFreedom, bool[] Points, bool[] Curves);

    private sealed record NativeReference(string Commit, NativeCase[] Cases);
}
