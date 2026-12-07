using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tests.BrepConverterTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class BrepSpineRegionSplitTests
{
    [Test]
    [Arguments("spine-distinct")]
    [Arguments("spine-paired")]
    [Arguments("spine-separated")]
    [Arguments("spine-searched")]
    [Arguments("nonspine")]
    public async Task Should_match_the_pinned_clockwise_loop_pairs_and_move_the_same_face_sides(string model)
    {
        var expected = (await SolidCoreReference.ReadObservations("spine_region_split", "TEDTOOLKIT_SPINE_REGION_SPLIT_REFERENCE"))[model];
        var source = model == "nonspine" ? BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2)
            : BrepConverter.ToKernel(ExpandOppositeSides(MakeSheets(model)), validateTopology: true);
        var split = source.SplitClosedRegionsAtEdge(new(0), findExterior: model is "spine-searched" or "nonspine");
        await Assert.That(split.NewRegions.Length).IsEqualTo((int)expected[0]);
        await Assert.That(split.NewShells.Length).IsEqualTo(split.NewRegions.Length);
        await Assert.That(split.Body.Shells.Length).IsEqualTo((int)expected[1]);
        await Assert.That(split.Body.GetRadialEdgeUses(new(0)).Length).IsEqualTo((int)expected[2]);
        await Assert.That(split.Body.GetShell(new(0)).Faces.Length).IsEqualTo((int)expected[3]);
        if (split.NewRegions.IsEmpty)
            await Assert.That(ReferenceEquals(source, split.Body)).IsTrue();
        for (var i = 0; i < split.NewRegions.Length; i++)
        {
            var start = 4 + (2 + source.Faces.Length) * i;
            var shell = split.Body.GetShell(split.NewShells[i]);
            await Assert.That(shell.Region).IsEqualTo(split.NewRegions[i]);
            await Assert.That(split.Body.GetRegion(shell.Region).IsVoid).IsEqualTo(expected[start] == 1);
            await Assert.That(shell.Faces.Length).IsEqualTo((int)expected[start + 1]);
            for (var f = 0; f < source.Faces.Length; f++)
            {
                var flags = (shell.Faces.Contains(new(new(f), false)) ? 1 : 0) +
                    (shell.Faces.Contains(new(new(f), true)) ? 2 : 0);
                await Assert.That(flags).IsEqualTo((int)expected[start + 2 + f]);
            }
        }
        await Assert.That(source.Regions.Length).IsEqualTo(1);
        var reconstructed = BrepConverter.ToKernel(BrepConverter.ToRecordWithRadialUses(split.Body));
        await Assert.That(reconstructed.Regions.Length).IsEqualTo(split.Body.Regions.Length);
        await Assert.That(reconstructed.GetRadialEdgeUses(new(0)).ToArray())
            .IsEquivalentTo(source.GetRadialEdgeUses(new(0)).ToArray());
    }

    [Test]
    public async Task Should_validate_the_edge_id_and_observe_cancellation()
    {
        var source = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        await Assert.That(() => source.SplitClosedRegionsAtEdge(new(-1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.SplitClosedRegionsAtEdge(new(0), cancellationToken: new(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    private static BrepRecord ExpandOppositeSides(BrepRecord record)
    {
        var shell = record.Shells[0];
        return record with
        {
            Shells = [shell with { Faces = [.. shell.Faces, .. shell.Faces.Select(side => side with { IsReversed = true })] }],
        };
    }

    private static BrepRecord MakeSheets(string model)
    {
        if (model == "spine-distinct")
        {
            var sheet = RadialTopologyTests.JoinedSheets([new(1, 0), new(0, 1), new(-1, 0)]);
            return sheet with { Edges = sheet.Edges.SetItem(0,
                sheet.Edges[0] with { Uses = [new(0, 0, 0, false), new(1, 0, 0, false), new(2, 0, 0, false)] }) };
        }
        var pair = RadialTopologyTests.JoinedSheets([new(1, 0), new(0, 1)]);
        var edges = pair.Edges.ToBuilder();
        edges[0] = edges[0] with
        {
            Uses = model is "spine-paired" or "spine-searched" ? [new(0, 0, 0, false), new(2, 0, 0, false), new(1, 0, 0, false)]
                : [new(0, 0, 0, false), new(1, 0, 0, false), new(2, 0, 0, false)],
        };
        for (var i = 1; i < 4; i++)
            edges[i] = edges[i] with { Uses = [new(0, 0, i, false), new(2, 0, i, false)] };
        return pair with
        {
            Edges = edges.MoveToImmutable(),
            Faces = pair.Faces.Add(pair.Faces[0] with { Loops = [pair.Loops.Length] }),
            Loops = pair.Loops.Add(pair.Loops[0]),
            Shells = [pair.Shells[0] with { Faces = pair.Shells[0].Faces.Add(new(2, false)) }],
        };
    }
}
