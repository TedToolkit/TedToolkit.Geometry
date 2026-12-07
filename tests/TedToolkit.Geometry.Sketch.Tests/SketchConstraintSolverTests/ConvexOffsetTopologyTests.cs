using System.Text.Json;

namespace TedToolkit.Geometry.Sketch.Tests.SketchConstraintSolverTests;

internal sealed class ConvexOffsetTopologyTests
{
    [Test]
    public async Task Should_retain_curve_and_point_identity_through_extinction_and_resurrection()
    {
        var native = NativeCase.Read("extinction-and-resurrection");
        var offset = SketchConvexOffset2d.Create(Sources());
        var before = Build(offset, Rounded(2, 2, 2, 2), 1.4);
        var dormant = Refresh(offset, Rounded(1, 1, 1, 1), before, default);
        var reopened = SketchConvexOffset2d.Create(Sources(), dormant.Roles.Select(role => role.Id).ToArray());
        var restored = Refresh(reopened, Rounded(2, 2, 2, 2), dormant, default);

        await Match(before, native.Stages[0]);
        await Match(dormant, native.Stages[1]);
        await Match(restored, native.Stages[2]);
        await Assert.That(dormant.Arcs.Length).IsEqualTo(4);
        await Assert.That(dormant.Points.Length).IsEqualTo(before.Points.Length);
        for (var index = 0; index < before.Roles.Length; index++)
        {
            var first = before.Roles[index];
            var hidden = dormant.Roles[index];
            await Assert.That((hidden.Id, hidden.Start, hidden.End)).IsEqualTo((first.Id, first.Start, first.End));
            await Assert.That(restored.Roles[index]).IsEqualTo(first);
            if (!hidden.Output.HasValue)
                await Assert.That(dormant.Points[hidden.Start].Position).IsEqualTo(dormant.Points[hidden.End].Position);
        }
    }

    [Test]
    public async Task Should_retire_a_clockwise_arc_at_exact_radius()
    {
        var native = NativeCase.Read("clockwise-exact-radius-threshold");
        var reversed = Sources().Reverse().Select(source => source with { Forward = false }).ToArray();
        var offset = SketchConvexOffset2d.Create(reversed);
        var result = Build(offset, Rounded(1.4, 1.4, 1.4, 1.4), -1.4);

        await Match(result, native.Stages[0]);
        await Assert.That(result.Roles.Count(role => role.Output.HasValue)).IsEqualTo(4);
    }

    [Test]
    public async Task Should_rebind_a_surviving_arc_after_an_earlier_arc_disappears()
    {
        var native = NativeCase.Read("surviving-arc-is-rebound");
        var offset = SketchConvexOffset2d.Create(Sources());
        var before = Build(offset, Rounded(2, 2, 2, 2, witness: true), 1.4);
        var retained = before.Roles[3].Output!.Value;
        var reservedNode = before.Roles[1].Start;
        var authored = new SketchSolveRequest2d
        {
            ArcConstraints = [new(ArcConstraintKind.Radius, retained.Index, 0.6)],
            PointConstraints = [new(PointConstraintKind.Coincident, reservedNode, 12)],
            ConstraintOrder = [new(SketchConstraintFamily2d.Arc, 0), new(SketchConstraintFamily2d.Point, 0)],
        };
        if (!offset.TryRefresh(Rounded(1, 2, 2, 2, witness: true), 1.4, before, authored, out var result, out var solved))
            throw new InvalidOperationException("The convex update was refused.");
        var rebound = result.Roles[3].Output!.Value;

        await Match(result, native.Stages[0]);
        await Assert.That(rebound.Index).IsNotEqualTo(retained.Index);
        await Assert.That(result.Roles[3].Id).IsEqualTo(before.Roles[3].Id);
        await Assert.That(solved.Points[12].Position).IsEqualTo(result.Points[reservedNode].Position);
    }

    [Test]
    public async Task Should_refuse_retirement_while_a_constraint_references_the_arc()
    {
        var native = NativeCase.Read("referenced-arc-cannot-retire");
        var offset = SketchConvexOffset2d.Create(Sources());
        var before = Build(offset, Rounded(2, 2, 2, 2), 1.4);
        var retired = before.Roles[1].Output!.Value;
        var accepted = offset.TryRefresh(Rounded(1, 2, 2, 2), 1.4, before,
            new SketchSolveRequest2d { ArcConstraints = [new(ArcConstraintKind.Radius, retired.Index, 0.6)] }, out var result, out var solve);

        await Assert.That(accepted).IsEqualTo(native.Accepted);
        await Assert.That(result is null && solve is null).IsTrue();
        await Match(before, native.Stages[0]);
        await Assert.That(before.SolveAttachments().Succeeded).IsTrue();
    }

    [Test]
    public async Task Should_build_the_same_convex_offset_in_a_translated_rotated_frame()
    {
        var native = NativeCase.Read("rotated-and-translated-convex-support");
        var offset = SketchConvexOffset2d.Create(Sources());
        var result = Build(offset, Rounded(1, 1, 1, 1, transform: true), 1.4);

        await Match(result, native.Stages[0]);
    }

    [Test]
    public async Task Should_detach_arc_centers_and_release_the_reserved_points()
    {
        var native = NativeCase.Read("detached-arc-keeps-its-center");
        var offset = SketchConvexOffset2d.Create(Sources());
        var before = Build(offset, Rounded(2, 2, 2, 2), 1.4);
        var detached = before.Detach();
        var points = detached.Points.ToArray();
        var arc = before.Roles[1].Output!.Value;
        var oldCenter = before.Arcs[arc.Index].Center;
        var freeCenter = detached.Arcs[arc.Index].Center;
        var oldPosition = points[oldCenter].Position;
        var reservedFree = !points[before.Roles[1].Start].IsFixed;
        points[oldCenter] = new(new(900, 501), true);

        await Match(before, native.Stages[0]);
        await Assert.That(freeCenter).IsNotEqualTo(oldCenter);
        await Assert.That(points[freeCenter].Position).IsEqualTo(oldPosition);
        await Assert.That(reservedFree).IsTrue();
    }

    [Test]
    public async Task Should_refuse_an_inset_that_eliminates_the_whole_region()
    {
        var native = NativeCase.Read("refuses-an-inset-with-no-material-region");
        var offset = SketchConvexOffset2d.Create(Sources());
        var before = Build(offset, Rounded(1, 1, 1, 1), 1.4);
        var accepted = offset.TryRefresh(Rounded(1, 1, 1, 1), 40, before, default, out var lost, out var solution);

        await Assert.That(accepted).IsEqualTo(native.Accepted);
        await Assert.That(lost is null && solution is null).IsTrue();
        await Match(before, native.Stages[0]);
    }

    [Test]
    public async Task Should_refuse_to_retire_a_curve_used_by_another_association()
    {
        var native = NativeCase.Read("dependent-offset-prevents-arc-retirement");
        var offset = SketchConvexOffset2d.Create(Sources());
        var before = Build(offset, Rounded(2, 2, 2, 2), 1.4);
        var dependency = before.Roles[1].Output!.Value;
        var accepted = offset.TryRefresh(Rounded(1, 2, 2, 2), 1.4, before, default,
            out var lost, out var solution, dependentSources: [dependency]);

        await Assert.That(accepted).IsEqualTo(native.Accepted);
        await Assert.That(lost is null && solution is null).IsTrue();
        await Match(before, native.Stages[0]);
    }

    private static SketchConvexOffsetGeometry2d Build(SketchConvexOffset2d offset, SketchSolveRequest2d source, double distance) =>
        offset.TryBuild(source, distance, out var geometry) ? geometry : throw new InvalidOperationException("The convex boundary was refused.");

    private static SketchConvexOffsetGeometry2d Refresh(SketchConvexOffset2d offset, SketchSolveRequest2d source,
        SketchConvexOffsetGeometry2d previous, SketchSolveRequest2d authored) =>
        offset.TryRefresh(source, 1.4, previous, authored, out var geometry, out _) ? geometry : throw new InvalidOperationException("The convex update was refused.");

    private static SketchOffsetSource2d[] Sources() =>
    [
        new(new(SketchCurveKind2d.Segment, 0)), new(new(SketchCurveKind2d.Arc, 0)),
        new(new(SketchCurveKind2d.Segment, 1)), new(new(SketchCurveKind2d.Arc, 1)),
        new(new(SketchCurveKind2d.Segment, 2)), new(new(SketchCurveKind2d.Arc, 2)),
        new(new(SketchCurveKind2d.Segment, 3)), new(new(SketchCurveKind2d.Arc, 3)),
    ];

    private static SketchSolveRequest2d Rounded(double a, double b, double c, double d, bool transform = false, bool witness = false)
    {
        const double x = 38;
        const double y = 33;
        Point2d[] nodes =
        [
            new(-x + d, -y), new(x - a, -y), new(x, -y + a), new(x, y - b), new(x - b, y), new(-x + c, y), new(-x, y - c), new(-x, -y + d),
            new(x - a, -y + a), new(x - b, y - b), new(-x + c, y - c), new(-x + d, -y + d),
        ];
        var (sin, cos) = Math.SinCos(0.317);
        var points = nodes.Select(p => new SketchPoint2d(transform ? new(1e6 + cos * p.X - sin * p.Y, -2e6 + sin * p.X + cos * p.Y) : p, true)).ToArray();
        if (witness)
            points = [.. points, new(new(37, -34))];
        return new(points)
        {
            Segments = new SketchSegment2d[] { new(0, 1), new(2, 3), new(4, 5), new(6, 7) },
            Arcs = new SketchArc2d[] { new(8, 1, 2), new(9, 3, 4), new(10, 5, 6), new(11, 7, 0) },
        };
    }

    private static async Task Match(SketchConvexOffsetGeometry2d geometry, NativeStage native)
    {
        await Assert.That(geometry.Roles.Length).IsEqualTo(native.Active.Length);
        for (var index = 0; index < geometry.Roles.Length; index++)
        {
            var role = geometry.Roles[index];
            await Assert.That(role.Output.HasValue).IsEqualTo(native.Active[index]);
            await Assert.That(geometry.Points[role.Start].Position.DistanceTo(new(native.Points[index][0], native.Points[index][1]))).IsLessThan(1e-7);
        }
    }

    private sealed record NativeCase(string Name, bool Accepted, NativeStage[] Stages)
    {
        internal static NativeCase Read(string name)
        {
            var path = Path.Combine(AppContext.BaseDirectory, "Reference", "convex_offset_topology.solidcraft.json");
            using var input = File.OpenRead(path);
            var file = JsonSerializer.Deserialize<NativeRun>(input, JsonSerializerOptions.Web);
            if (file?.Commit != "13a6beea21ffc0b256c746c4d794a2e9fa572c89")
                throw new InvalidDataException("The convex offset reference must match the SolidCraft pin.");
            return file.Cases.Single(observation => observation.Name == name);
        }
    }

    private sealed record NativeRun(string Commit, NativeCase[] Cases);
    private sealed record NativeStage(double[][] Points, bool[] Active);
}
