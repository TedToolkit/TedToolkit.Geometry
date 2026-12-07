using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class DogboneBodyTests
{
    private const double Radius = 1.5;
    private static readonly DogboneBodyOptions Options = new(new(Radius, new DogboneStyle.Normal()));

    [Test]
    public async Task Should_find_the_same_four_blind_pocket_corners_by_edge_or_floor()
    {
        var source = CreatePocket();
        var floor = source.PickDogboneFaces([new(20, 15, 4), new(20, 15, 50)], 0);
        await Assert.That(floor[0].HasValue).IsTrue();
        await Assert.That(floor[1].HasValue).IsFalse();

        var edges = Enumerable.Range(0, source.Edges.Length).Select(index => new BrepEdgeId(index))
            .Where(id =>
            {
                var edge = source.GetEdge(id);
                return edge.StartVertex is { } start && edge.EndVertex is { } end &&
                    IsPocketCorner(source.GetVertex(start).Point, source.GetVertex(end).Point);
            }).ToArray();
        await Assert.That(edges.Length).IsEqualTo(4);

        var byEdge = source.PlanDogboneReliefs(Options, edges);
        var byFace = source.PlanDogboneReliefs(Options, faces: [floor[0]!.Value]);
        var mixed = source.PlanDogboneReliefs(Options with { Along = new Vector3d(1, 0, 0) },
            [edges[0], edges[0]], [floor[0]!.Value]);
        var offAxis = source.PlanDogboneReliefs(Options with { Along = new Vector3d(1, 0, 0) },
            [edges[0], edges[0]]);
        await Assert.That(byFace.Tools.Length).IsEqualTo(4);
        await Assert.That(byFace.Skipped.Length).IsEqualTo(0);
        await Assert.That(byFace.Tools.ToArray().SequenceEqual(byEdge.Tools.ToArray())).IsTrue();
        await Assert.That(byFace.Tools.ToArray().SequenceEqual(mixed.Tools.ToArray())).IsTrue();
        await Assert.That(mixed.Skipped.Length).IsEqualTo(0);
        await Assert.That(offAxis.Skipped.Length).IsEqualTo(1);
        await Assert.That(offAxis.Skipped[0].Reason).IsEqualTo(DogboneSkipReason.NotAlong);

        var inset = Radius / Math.Sqrt(2);
        foreach (var tool in byFace.Tools.ToArray())
        {
            var cylinder = tool.Cylinder;
            var otherEnd = cylinder.Base.Z + cylinder.Axis.Z * cylinder.Height;
            await Assert.That(Math.Min(cylinder.Base.Z, otherEnd)).IsEqualTo(4).Within(1e-9);
            await Assert.That(Math.Max(cylinder.Base.Z, otherEnd)).IsEqualTo(10 + Radius).Within(1e-9);
            await Assert.That(cylinder.Base.X).IsEqualTo(tool.At.X + (tool.At.X < 20 ? inset : -inset)).Within(1e-9);
            await Assert.That(cylinder.Base.Y).IsEqualTo(tool.At.Y + (tool.At.Y < 15 ? inset : -inset)).Within(1e-9);
        }
    }

    [Test]
    public async Task Should_skip_the_outer_corners_and_extend_through_slot_cutters_at_both_ends()
    {
        var blank = BrepPrimitives.CreateBox(default, 40, 30, 10);
        var slot = BrepPrimitives.CreateBox(default, 20, 6, 12).Translate(new(10, 12, -1));
        var source = Brep.Boolean(blank, slot, BrepBooleanOperation.Difference);
        var face = source.PickDogboneFaces([new(2, 3, 10)], 1e-9).Single()!.Value;
        var portable = BrepConverter.ToRecord(source);
        var plan = BrepOperations.PlanDogboneReliefs(portable, Options, faces: [face]);

        await Assert.That(plan.Tools.Length).IsEqualTo(4);
        await Assert.That(plan.Skipped.Length).IsEqualTo(4);
        await Assert.That(plan.Skipped.ToArray().All(skip => skip.Reason == DogboneSkipReason.Corner &&
            skip.Corner == DogboneReliefKind.Convex)).IsTrue();
        foreach (var tool in plan.Tools.ToArray())
        {
            var cylinder = tool.Cylinder;
            var otherEnd = cylinder.Base.Z + cylinder.Axis.Z * cylinder.Height;
            await Assert.That(Math.Min(cylinder.Base.Z, otherEnd)).IsEqualTo(-Radius).Within(1e-9);
            await Assert.That(Math.Max(cylinder.Base.Z, otherEnd)).IsEqualTo(10 + Radius).Within(1e-9);
        }

        var result = BrepConverter.ToKernel(BrepOperations.CutDogboneReliefs(portable, Options, out _, faces: [face]));
        const double original = 40 * 30 * 10 - 20 * 6 * 10;
        var removed = 4 * (Math.PI / 2 - 1) * Radius * Radius * 10;
        await Assert.That(result.GetVolume()).IsEqualTo(original - removed).Within(original * 1e-6);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_cut_the_four_blind_reliefs_without_passing_through_the_floor()
    {
        var source = CreatePocket();
        var floor = source.PickDogboneFaces([new(20, 15, 4)], 0).Single()!.Value;
        var plan = source.PlanDogboneReliefs(Options, faces: [floor]);
        var result = source.ApplyDogboneReliefs(plan);
        const double original = 40 * 30 * 10 - 20 * 14 * 6;
        var removed = 4 * (Math.PI / 2 - 1) * Radius * Radius * 6;
        await Assert.That(source.GetVolume()).IsEqualTo(original).Within(original * 1e-6);
        await Assert.That(result.GetVolume()).IsEqualTo(original - removed).Within(original * 1e-6);
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckTopology().Length).IsEqualTo(0);
    }

    private static Brep CreatePocket()
    {
        var blank = BrepPrimitives.CreateBox(default, 40, 30, 10);
        var pocket = BrepPrimitives.CreateBox(default, 20, 14, 7).Translate(new(10, 8, 4));
        return Brep.Boolean(blank, pocket, BrepBooleanOperation.Difference);
    }

    private static bool IsPocketCorner(Point3d a, Point3d b) =>
        (Math.Abs(a.X - 10) < 1e-9 || Math.Abs(a.X - 30) < 1e-9) &&
        (Math.Abs(a.Y - 8) < 1e-9 || Math.Abs(a.Y - 22) < 1e-9) &&
        Math.Abs(a.X - b.X) < 1e-9 && Math.Abs(a.Y - b.Y) < 1e-9 && Math.Abs(a.Z - b.Z) > 1e-9;
}
