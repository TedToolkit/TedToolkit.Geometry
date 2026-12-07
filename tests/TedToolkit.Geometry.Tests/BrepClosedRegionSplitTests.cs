using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepClosedRegionSplitTests
{
    [Test]
    [Arguments("inside-box", false, true, false, false)]
    [Arguments("outside-box", true, true, false, false)]
    [Arguments("keep-exterior", true, false, false, false)]
    [Arguments("inside-cylinder", false, true, true, false)]
    [Arguments("redistribute-from-inside", false, true, false, true)]
    [Arguments("redistribute-from-outside", true, true, false, true)]
    public async Task Should_partition_closed_radial_sides_and_keep_existing_ids(string variant, bool outward, bool search,
        bool curved, bool detached)
    {
        var expected = (await SolidCoreReference.ReadObservations("closed_region_split", "TEDTOOLKIT_CLOSED_REGION_SPLIT_REFERENCE"))[variant];
        var solid = curved ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4) : Box();
        var exterior = solid.Shells.ToArray().Single(shell => solid.GetRegion(shell.Region).IsExterior);
        var interior = solid.Shells.ToArray().Single(shell => !solid.GetRegion(shell.Region).IsExterior);
        var seed = (outward ? exterior : interior).Faces[0];
        var undistributed = new Brep(solid.Vertices.ToArray(), solid.Edges.ToArray(), solid.Loops.ToArray(), solid.Faces.ToArray(),
            [new(new(0), [.. exterior.Faces, .. interior.Faces])], [new(true, [new(0)])]);
        if (detached)
            undistributed = BrepStitcher.Compose([undistributed, MakePoint(1), MakePoint(3), MakeWire(1), MakeWire(3)],
                preserveRadialOrder: true);
        var split = undistributed.SplitClosedRegion(seed, search);
        await Assert.That(split).IsNotNull();
        if (split is null)
            return;

        var body = split.Body;
        var newRegion = body.GetRegion(split.NewRegion);
        var oldRegion = body.GetRegion(body.GetShell(new(0)).Region);
        await Assert.That(split.NewShell.Index).IsEqualTo(undistributed.Shells.Length);
        await Assert.That(split.NewRegion.Index).IsEqualTo(expected[4] == 1 ? 0 : undistributed.Regions.Length);
        await Assert.That(body.Regions[0].IsExterior).IsTrue();
        await Assert.That(newRegion.Shells[0]).IsEqualTo(split.NewShell);
        await Assert.That(body.Regions.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Shells.Length).IsEqualTo((int)expected[2]);
        await Assert.That(body.GetShell(split.NewShell).Faces.Length).IsEqualTo((int)expected[3]);
        await Assert.That(newRegion.IsExterior).IsEqualTo(expected[4] == 1);
        await Assert.That(newRegion.IsVoid).IsEqualTo(expected[5] == 1);
        await Assert.That(oldRegion.IsExterior).IsEqualTo(expected[6] == 1);
        await Assert.That(oldRegion.IsVoid).IsEqualTo(expected[7] == 1);
        await Assert.That(newRegion.Shells.Length).IsEqualTo((int)expected[8]);
        await Assert.That(body.GetShell(split.NewShell).Faces.Contains(seed)).IsTrue();
        var mate = seed with { IsReversed = !seed.IsReversed };
        await Assert.That(body.GetShell(new(0)).Faces.Contains(mate)).IsTrue();
        await Assert.That(undistributed.Shells[0].Faces.Length).IsEqualTo(2 * solid.Faces.Length);
        await Assert.That(undistributed.Regions.Length).IsEqualTo(1);
        await Assert.That(body.Vertices.ToArray()).IsEquivalentTo(undistributed.Vertices.ToArray());
        for (var i = 1; i < undistributed.Shells.Length; i++)
            await Assert.That(body.GetShell(new(i)).Region == split.NewRegion).IsEqualTo(expected[8 + i] == 1);

        var reconstructed = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(body), validateTopology: true);
        await Assert.That(reconstructed.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(reconstructed.GetMaterialCensus()).IsEqualTo((1, 0));
        var magnitude = curved ? 16 * Math.PI : 24;
        var volume = search ? magnitude : -magnitude;
        await Assert.That(Math.Abs(reconstructed.GetVolume() - volume)).IsLessThan(1e-5);
        for (var i = 0; i < body.Edges.Length; i++)
            await Assert.That(reconstructed.GetRadialEdgeUses(new(i)).ToArray()).IsEquivalentTo(undistributed.GetRadialEdgeUses(new(i)).ToArray());
    }

    [Test]
    public async Task Should_move_an_attached_wire_chain_as_one_component()
    {
        var expected = (await SolidCoreReference.ReadObservations("closed_region_split", "TEDTOOLKIT_CLOSED_REGION_SPLIT_REFERENCE"))
            ["attached-wires"];
        var solid = Box();
        var exterior = solid.Shells.ToArray().Single(shell => solid.GetRegion(shell.Region).IsExterior);
        var interior = solid.Shells.ToArray().Single(shell => !solid.GetRegion(shell.Region).IsExterior);
        var vertices = solid.Vertices.ToArray().ToList();
        var edges = solid.Edges.ToArray().ToList();
        var wires = new List<BrepEdgeId>();
        Attach(new(0, 0, 0), new(.5, .4, .3), new(1, .8, .6));
        Attach(new(2, 3, 4), new(2.5, 3.4, 4.3), new(3, 3.8, 4.6));
        var source = new Brep(vertices.ToArray(), edges.ToArray(), solid.Loops.ToArray(), solid.Faces.ToArray(),
            [new(new(0), [.. exterior.Faces, .. interior.Faces], wires.ToArray())], [new(true, [new(0)])]);
        var result = source.SplitClosedRegion(interior.Faces[0]);
        await Assert.That(result).IsNotNull();
        if (result is null)
            return;

        var record = BrepConverter.ToRecordWithRadialUses(result.Body);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var moved = body.GetShell(result.NewShell);
        var remaining = body.GetShell(new(0));
        await Assert.That(body.Regions.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Shells.Length).IsEqualTo((int)expected[1]);
        await Assert.That(moved.WireEdges.Length).IsEqualTo((int)expected[2]);
        await Assert.That(remaining.WireEdges.Length).IsEqualTo((int)expected[3]);
        await Assert.That(body.GetRegion(result.NewRegion).IsExterior).IsEqualTo(expected[4] == 1);
        for (var i = 0; i < wires.Count; i++)
            await Assert.That(moved.WireEdges.Contains(wires[i])).IsEqualTo(expected[i + 5] == 1);
        await Assert.That(source.GetShell(new(0)).WireEdges.Length).IsEqualTo(4);
        await Assert.That(body.CheckTopology().Length).IsEqualTo(0);
        var material = record.Regions[result.NewRegion.Index];
        var wrongSide = material with { Shells = [material.Shells[0] with { IsReversed = true }] };
        var invalid = record with { Regions = record.Regions.SetItem(result.NewRegion.Index, wrongSide) };
        await Assert.That(() => invalid.ValidateTopology()).Throws<ArgumentException>();

        void Attach(Point3d corner, Point3d mid, Point3d end)
        {
            var anchor = new BrepVertexId(vertices.FindIndex(vertex => vertex.Point == corner));
            var turn = new BrepVertexId(vertices.Count);
            var tip = new BrepVertexId(vertices.Count + 1);
            vertices.Add(new(mid));
            vertices.Add(new(end));
            wires.Add(new(edges.Count));
            edges.Add(new(new LineSegment3d(corner, mid), new(0, 1), anchor, turn));
            wires.Add(new(edges.Count));
            edges.Add(new(new LineSegment3d(mid, end), new(0, 1), turn, tip));
        }
    }

    [Test]
    [Arguments("lamina-refusal")]
    [Arguments("already-separated")]
    public async Task Should_leave_an_open_or_already_partitioned_boundary_alone(string variant)
    {
        var expected = (await SolidCoreReference.ReadObservations("closed_region_split", "TEDTOOLKIT_CLOSED_REGION_SPLIT_REFERENCE"))[variant];
        var input = variant == "lamina-refusal" ? BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2) : Box();
        await Assert.That(expected[0]).IsEqualTo(0);
        await Assert.That(input.SplitClosedRegion(new(new(0), false))).IsNull();
        await Assert.That(input.Regions.Length).IsEqualTo((int)expected[1]);
        await Assert.That(input.Shells.Length).IsEqualTo((int)expected[2]);
    }

    [Test]
    public async Task Should_check_the_seed_and_observe_cancellation()
    {
        var box = Box();
        await Assert.That(() => box.SplitClosedRegion(new(new(-1), false))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => box.SplitClosedRegion(new(new(0), false), cancellationToken: new(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 3, 4);

    private static Brep MakePoint(double x) => new([new(new(x, .7, .8))], [], [], [],
        [new(new(0), [], [], new(0))], [new(true, [new(0)])]);

    private static Brep MakeWire(double x)
    {
        Point3d first = new(x, 1.7, 1.8);
        Point3d second = new(x, 2.2, 1.8);
        return new([new(first), new(second)], [new(new LineSegment3d(first, second), new(0, 1), new(0), new(1))], [], [],
            [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
    }
}
