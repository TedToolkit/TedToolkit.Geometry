using System.Collections.Immutable;
using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class OffsetChainTests
{
    [Test]
    public async Task Should_rejoin_a_corner_and_reposition_its_attachment_after_a_distance_edit()
    {
        var native = NativeCase.Read("joint-follows-a-distance-edit-and-carries-its-attachment");
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(10, 0), true), new(new(10, 8), true), new(new(0, 1)), new(new(9, 1)), new(new(9, 8)), new(new(9, 1))];
        SketchSegment2d[] segments = [new(0, 1), new(1, 2), new(3, 4), new(4, 5)];
        PointConstraint2d[] attachments = [new(PointConstraintKind.Coincident, 4, 6)];
        var chain = new SketchOffsetChain2d([new(Segment(0), Segment(2)), new(Segment(1), Segment(3))], 1);
        var previous = SketchConstraintSolver.SolveWithOffsetChains(new(points) { Segments = segments, PointConstraints = attachments }, [chain]);
        var result = SketchConstraintSolver.SolveWithOffsetChains(new(previous.Points.AsSpan()) { Segments = segments, PointConstraints = attachments },
            [chain with { Distance = 2 }], previous: previous);

        await Assert.That(previous.Succeeded).IsTrue();
        await Match(result, native, 3, 4, 5, 6);
        await Assert.That(result.Segments.SequenceEqual(segments)).IsTrue();
    }

    [Test]
    public async Task Should_trim_a_line_and_arc_at_the_nearest_support_intersection()
    {
        var native = NativeCase.Read("segment-to-arc-uses-the-nearest-support-intersection");
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(3, 0), true), new(new(5, 0), true), new(new(3, 2), true), new(new(0, 0.5)), new(new(4.4, 0.5)), new(new(3, 1.5))];
        var chain = new SketchOffsetChain2d([new(Segment(0), Segment(1)), new(Arc(0), Arc(1))], 0.5);
        var result = SketchConstraintSolver.SolveWithOffsetChains(new(points)
        {
            Segments = [new(0, 2), new(4, 5)], Arcs = [new(1, 2, 3), new(1, 5, 6)],
        }, [chain]);

        await Match(result, native, 4, 5, 6);
        await Assert.That(result.Segments[1].End).IsEqualTo(result.Arcs[1].Start);
    }

    [Test]
    public async Task Should_prefer_the_arc_intersection_that_shortens_both_pieces_when_distances_tie()
    {
        var native = NativeCase.Read("equidistant-arc-crossings-choose-the-shortened-branches");
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(6, 0), true), new(new(0, -3), true), new(new(3, 0), true), new(new(6, -3), true),
            new(new(0, -4)), new(new(3, -2.7)), new(new(6, -4))];
        var chain = new SketchOffsetChain2d([new(Arc(0), Arc(2)), new(Arc(1), Arc(3))], -1);
        var result = SketchConstraintSolver.SolveWithOffsetChains(new(points)
        {
            Arcs = [new(0, 2, 3), new(1, 3, 4), new(0, 5, 6), new(1, 6, 7)],
        }, [chain]);

        await Match(result, native, 5, 6, 7);
        await Assert.That(result.Points[6].Position.Y).IsLessThan(0d);
    }

    [Test]
    public async Task Should_keep_the_allocated_round_and_join_its_two_tangent_endpoints()
    {
        var native = NativeCase.Read("a-bound-round-joins-the-two-offset-ends");
        SketchPoint2d[] points =
        [new(new(0, 0), true), new(new(10, 0), true), new(new(10, 8), true), new(new(0, -1)), new(new(10, -1)), new(new(11, 0)), new(new(11, 8))];
        var chain = new SketchOffsetChain2d([new(Segment(0), Segment(2)), new(Segment(1), Segment(3))], -2) { Rounds = [new(0, 0)] };
        var result = SketchConstraintSolver.SolveWithOffsetChains(new(points)
        {
            Segments = [new(0, 1), new(1, 2), new(3, 4), new(5, 6)], Arcs = [new(1, 4, 5)],
        }, [chain]);

        await Match(result, native, 3, 4, 5, 6);
        await Assert.That(result.Arcs[0]).IsEqualTo(new SketchArc2d(1, 4, 5));
    }

    [Test]
    [Arguments(false, "closed-chain-joins-across-the-seam", 1d)]
    [Arguments(true, "crossing-inset-keeps-the-earlier-closed-chain", 1.25d)]
    public async Task Should_close_the_seam_and_reject_an_inset_that_crosses(bool narrow, string name, double changed)
    {
        var native = NativeCase.Read(name);
        Point2d[] vertices = narrow
            ? [new(0, 0), new(5, 0), new(5, 2), new(9, 2), new(9, 0), new(14, 0), new(14, 6), new(9, 6), new(9, 4), new(5, 4), new(5, 6), new(0, 6)]
            : [new(0, 0), new(10, 0), new(10, 6), new(0, 6)];
        var count = vertices.Length;
        var points = new SketchPoint2d[2 * count];
        var segments = new SketchSegment2d[2 * count];
        var pieces = ImmutableArray.CreateBuilder<SketchOffsetChainPiece2d>(count);
        for (var index = 0; index < count; index++)
        {
            var next = (index + 1) % count;
            points[index] = new(vertices[index], true);
            points[index + count] = new(vertices[index]);
            segments[index] = new(index, next);
            segments[index + count] = new(index + count, next + count);
            pieces.Add(new(Segment(index), Segment(index + count)));
        }
        var chain = new SketchOffsetChain2d(pieces.MoveToImmutable(), 0.5, Closed: true);
        var previous = SketchConstraintSolver.SolveWithOffsetChains(new(points) { Segments = segments }, [chain]);
        var result = SketchConstraintSolver.SolveWithOffsetChains(new(previous.Points.AsSpan()) { Segments = segments },
            [chain with { Distance = changed }], previous: previous);

        await Assert.That(previous.Succeeded).IsTrue();
        await Match(result, native, Enumerable.Range(count, count).ToArray());
        if (narrow)
        {
            await Assert.That(result.Points.SequenceEqual(previous.Points)).IsTrue();
            await Assert.That(result.FailingOffsets.Single()).IsEqualTo(Segment(count));
        }
    }

    private static async Task Match(SketchSolveResult2d result, NativeCase native, params int[] points)
    {
        await Assert.That(result.Succeeded).IsEqualTo(native.Succeeded);
        for (var index = 0; index < points.Length; index++)
            await Assert.That(result.Points[points[index]].Position.DistanceTo(native.PointAt(index))).IsLessThan(1e-7);
    }

    private static SketchCurveRef2d Segment(int index) => new(SketchCurveKind2d.Segment, index);

    private static SketchCurveRef2d Arc(int index) => new(SketchCurveKind2d.Arc, index);

    private sealed record NativeCase(string Name, bool Succeeded, double[][] Points)
    {
        internal static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "offset_chains.solidcraft.json");
            using var input = File.OpenRead(path);
            var native = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
            if (native?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The offset chain reference must match the SolidCraft pin.");

            return native.Cases.Single(observation => observation.Name == name);
        }

        internal Point2d PointAt(int index) => new(Points[index][0], Points[index][1]);
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
}
