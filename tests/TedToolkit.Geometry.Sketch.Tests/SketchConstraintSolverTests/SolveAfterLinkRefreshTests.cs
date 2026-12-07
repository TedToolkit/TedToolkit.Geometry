using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class SolveAfterLinkRefreshTests
{
    /// <summary>Keeps the signed side of a planar point when its fixed reference line moves across it.</summary>
    [Test]
    public async Task Should_keep_the_original_side_of_an_unsigned_line_offset()
    {
        var native = Read("point-stays-on-its-side-of-a-moving-line");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(0, 50), true), new(new(80, 50), true), new(new(40, 45))];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(1, 2)],
            PointConstraints = [new(PointConstraintKind.DistanceX, 0, 3) { Value = 40 }],
            PointCurveConstraints = [new(PointCurveConstraintKind.LineDistance, 3, new(SketchCurveKind2d.Segment, 0)) { Value = 5 }],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before, [new(1, new(0, 20)), new(2, new(80, 20))]);

        await Match(result, native, [1, 2, 3]);
        await Assert.That(result.LinkContinuationSteps).IsGreaterThan(0);
        await Assert.That(points[1].Position).IsEqualTo(new Point2d(0, 50));
    }

    /// <summary>Preserves the direction of an axis distance when its fixed endpoint moves past the previous solution.</summary>
    [Test]
    public async Task Should_keep_an_axis_distance_on_its_original_side()
    {
        var native = Read("axis-distance-follows-a-moving-link");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(80, 50), true), new(new(40, 45))];
        var request = new SketchSolveRequest2d(points)
        {
            PointConstraints =
            [
                new(PointConstraintKind.DistanceX, 0, 2) { Value = 40 },
                new(PointConstraintKind.DistanceY, 1, 2) { Value = 5 },
            ],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before, [new(1, new(80, 20))]);

        await Match(result, native, [1, 2]);
    }

    /// <summary>Retains the turn of a corner whose two distance circles are centered on a moving base.</summary>
    [Test]
    public async Task Should_keep_the_corner_below_its_translated_anchors()
    {
        var native = Read("corner-follows-two-moving-anchors");
        SketchPoint2d[] points = [new(new(0, 50), true), new(new(80, 50), true), new(new(40, 20))];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1)],
            PointConstraints =
            [
                new(PointConstraintKind.Distance, 0, 2) { Value = 50 },
                new(PointConstraintKind.Distance, 1, 2) { Value = 50 },
            ],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before, [new(0, new(0, -200)), new(1, new(80, -200))]);

        await Match(result, native, [0, 1, 2]);
    }

    /// <summary>Follows the same tangent of a circle across a long source motion.</summary>
    [Test]
    public async Task Should_keep_a_line_on_the_original_side_of_a_distant_circle()
    {
        var native = Read("line-keeps-its-tangent-side-of-a-distant-circle");
        SketchPoint2d[] points = [new(new(0, 0)), new(new(-20, 3)), new(new(20, 3))];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(1, 2)],
            Circles = [new(0, 3, IsFixed: true)],
            PointConstraints = [new(PointConstraintKind.DistanceX, 1, 0) { Value = 20 }],
            SegmentConstraints = [new(SegmentConstraintKind.Horizontal, 0), new(SegmentConstraintKind.Length, 0) { Value = 40 }],
            CurvePairConstraints = [new(CurvePairConstraintKind.Tangent, new(SketchCurveKind2d.Segment, 0), new(SketchCurveKind2d.Circle, 0))],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before, [new(0, new(0, 2000))]);

        await Match(result, native, [0, 1, 2], [0]);
        await Assert.That(result.LinkContinuationSteps).IsGreaterThan(0);
    }

    /// <summary>Changes a fixed circle radius and preserves which concentric circle contains the other.</summary>
    [Test]
    public async Task Should_follow_a_growing_circle_without_exchanging_the_nested_radii()
    {
        var native = Read("nested-circle-keeps-radius-order-after-source-growth");
        SketchPoint2d[] points = [new(new(0, 0)), new(new(0, 0))];
        var request = new SketchSolveRequest2d(points)
        {
            Circles = [new(0, 25, IsFixed: true), new(1, 30)],
            PointConstraints = [new(PointConstraintKind.Coincident, 0, 1)],
            CurvePairConstraints =
            [
                new(CurvePairConstraintKind.RoundDistance, new(SketchCurveKind2d.Circle, 1), new(SketchCurveKind2d.Circle, 0))
                { GapKind = RoundGapKind.Nested, Value = 5 },
            ],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before, [], [new(0, 50)]);

        await Match(result, native, [0, 1], [0, 1]);
        await Assert.That(native.Walked).IsTrue();
    }

    /// <summary>Turns a parallel and a square segment with their linked line while keeping their original senses.</summary>
    [Test]
    public async Task Should_keep_line_senses_when_a_linked_direction_quarter_turns()
    {
        var native = Read("linked-axis-turns-parallel-and-square-lines");
        SketchPoint2d[] points =
        [
            new(new(2, 2), true), new(new(12, 2), true), new(new(0, 0), true), new(new(5, 0)), new(new(0, 5)),
        ];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1), new(2, 3), new(2, 4)],
            SegmentConstraints = [new(SegmentConstraintKind.Length, 1) { Value = 5 }, new(SegmentConstraintKind.Length, 2) { Value = 5 }],
            SegmentRelations = [new(SegmentRelationKind.Parallel, 0, 1), new(SegmentRelationKind.Perpendicular, 0, 2)],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before, [new(1, new(2, 12))]);

        await Match(result, native, [3, 4]);
        await Assert.That(result.LinkContinuationSteps).IsGreaterThan(0);
    }

    /// <summary>Follows an authored fraction along a fixed arc that was translated, resized, and turned.</summary>
    [Test]
    public async Task Should_recompute_a_point_along_a_refreshed_fixed_arc()
    {
        var native = Read("point-along-a-refreshed-arc");
        var middle = 4 / Math.Sqrt(2);
        SketchPoint2d[] points = [new(new(0, 0)), new(new(4, 0)), new(new(0, 4)), new(new(middle, middle))];
        var request = new SketchSolveRequest2d(points)
        {
            Arcs = [new(0, 1, 2, IsFixed: true)],
            PointCurveConstraints = [new(PointCurveConstraintKind.PointAlong, 3, new(SketchCurveKind2d.Arc, 0)) { Value = .5 }],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before,
            [new(0, new(10, 20)), new(1, new(10, 27)), new(2, new(3, 20))]);

        await Match(result, native, [3]);
        await Assert.That(result.GetArcDimensions(0).Radius).IsEqualTo(7).Within(1e-8);
    }

    /// <summary>Follows an arc that changes sweep and radius without using inconsistent intermediate radii.</summary>
    [Test]
    public async Task Should_keep_the_same_tangent_as_a_fixed_arc_changes_shape()
    {
        var native = Read("tangent-to-a-reshaped-distant-arc");
        SketchPoint2d[] points = [new(new(0, 0)), new(new(3, 0)), new(new(-3, 0)), new(new(-20, 3)), new(new(20, 3))];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(3, 4)],
            Arcs = [new(0, 1, 2, IsFixed: true)],
            PointConstraints = [new(PointConstraintKind.DistanceX, 3, 0) { Value = 20 }],
            SegmentConstraints = [new(SegmentConstraintKind.Horizontal, 0), new(SegmentConstraintKind.Length, 0) { Value = 40 }],
            CurvePairConstraints = [new(CurvePairConstraintKind.Tangent, new(SketchCurveKind2d.Segment, 0), new(SketchCurveKind2d.Arc, 0))],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before,
            [new(0, new(0, 100)), new(1, new(5, 100)), new(2, new(-3, 104))]);

        await Match(result, native, [0, 3, 4]);
        await Assert.That(result.LinkContinuationSteps).IsGreaterThan(0);
        await Assert.That(result.GetArcDimensions(0).Radius).IsEqualTo(5).Within(1e-8);
    }

    /// <summary>Retains fixed positions and radii when their sources are lost or frozen.</summary>
    [Test]
    public async Task Should_retain_the_stored_geometry_of_unavailable_links()
    {
        var native = Read("lost-and-frozen-links-use-stored-geometry");
        SketchPoint2d[] points = [new(new(2, 3), true), new(new(20, 30))];
        var request = new SketchSolveRequest2d(points) { Circles = [new(1, 5, IsFixed: true)] };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before,
            [new(0, new(500, 500), SketchLinkState2d.Lost), new(1, new(600, 600), SketchLinkState2d.Frozen)],
            [new(0, 500, SketchLinkState2d.Frozen)]);

        await Match(result, native, [0, 1], [0]);
        await Assert.That(ReferenceEquals(result, before)).IsTrue();
    }

    /// <summary>Retains all prior positions when a refreshed base makes both distance constraints incompatible.</summary>
    [Test]
    public async Task Should_rollback_a_refresh_when_its_corner_cannot_be_solved()
    {
        var native = Read("unreachable-corner-after-source-refresh");
        SketchPoint2d[] points = [new(new(0, 0), true), new(new(6, 0), true), new(new(3, 4))];
        var request = new SketchSolveRequest2d(points)
        {
            Segments = [new(0, 1)],
            PointConstraints = [new(PointConstraintKind.Distance, 0, 2) { Value = 5 }, new(PointConstraintKind.Distance, 1, 2) { Value = 5 }],
        };
        var before = SketchConstraintSolver.Solve(request);
        var result = SketchConstraintSolver.SolveAfterLinkRefresh(request, before, [new(1, new(30, 0))]);

        await Assert.That(result.Succeeded).IsEqualTo(native.Kept);
        await Assert.That(result.Points.SequenceEqual(before.Points)).IsTrue();
        await Assert.That(!result.FailingConstraints.IsEmpty).IsTrue();
        await Assert.That(native.Points[1][0]).IsEqualTo(30);
    }

    private static async Task Match(SketchSolveResult2d result, NativeCase native, int[] points, int[]? circles = null)
    {
        await Assert.That(result.Succeeded).IsEqualTo(native.Kept);
        for (var index = 0; index < points.Length; index++)
        {
            var at = result.Points[points[index]].Position;
            await Assert.That(at.X).IsEqualTo(native.Points[index][0]).Within(1e-7);
            await Assert.That(at.Y).IsEqualTo(native.Points[index][1]).Within(1e-7);
        }
        if (circles is not null)
            for (var index = 0; index < circles.Length; index++)
                await Assert.That(result.Circles[circles[index]].Radius).IsEqualTo(native.Radii[index]).Within(1e-7);
    }

    private static NativeCase Read(string name)
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "link_refresh.solidcraft.json");
        using var input = File.OpenRead(path);
        var reference = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
        if (reference?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
            throw new InvalidDataException("The planar link reference must match the SolidCraft pin.");

        return reference.Cases.Single(item => item.Name == name);
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
    private sealed record NativeCase(string Name, bool Kept, bool Walked, double[][] Points, double[] Radii);
}
