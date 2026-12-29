// Adapts the cavity records in solidcore/tests/brep_file_round_trip.rs. See NOTICE.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepConverterTests;

internal sealed class BrepCavityOrientationParityTests
{
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_read_an_inside_out_ten_cube_as_a_void_in_a_twenty_cube(bool validateTopology)
    {
        var right = HollowBlock(20, [new(5, 5, 5)], [10]);
        var wrong = TurnSides(right, 1);
        var imported = validateTopology ? BrepConverter.ToKernel(wrong, validateTopology: true) : BrepConverter.ToKernel(wrong);
        var correct = BrepConverter.ToKernel(right, validateTopology);
        await Assert.That(Counts(imported)).IsEqualTo((12, 24, 16, 3, 4));
        await Assert.That(imported.IsManifoldSolid).IsTrue();
        await Assert.That(imported.GetVolume()).IsEqualTo(7000d).Within(.007);
        await Assert.That(imported.GetSurfaceArea()).IsEqualTo(3000d).Within(.003);
        await Assert.That(SameSides(imported, correct)).IsTrue();
        await Assert.That(SameSides(BrepConverter.ReadUnorientedKernel(wrong), correct)).IsFalse();
        await Assert.That(BrepConverter.ReadUnorientedKernel(wrong).GetVolume()).IsEqualTo(9000d).Within(.009);
        for (var i = 0; i < imported.Edges.Length; i++)
        {
            var read = imported.GetRadialEdgeUses(new(i)).ToArray();
            await Assert.That(read.SequenceEqual(correct.GetRadialEdgeUses(new(i)).ToArray())).IsTrue();
        }
    }

    [Test]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_decide_each_reversed_void_shell_independently(int reversed)
    {
        var right = HollowBlock(40, [new(5, 5, 5), new(25, 6, 6)], [10, 8]);
        var record = right;
        if ((reversed & 1) != 0)
            record = TurnSides(record, 1);
        if ((reversed & 2) != 0)
            record = TurnSides(record, 2);

        var body = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(Counts(body)).IsEqualTo((18, 36, 24, 4, 6));
        await Assert.That(body.GetMaterialCensus()).IsEqualTo((1, 2));
        await Assert.That(SameSides(body, BrepConverter.ToKernel(right))).IsTrue();
        await Assert.That(body.GetVolume()).IsEqualTo(14488d).Within(.014488);
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(4984d).Within(.004984);
    }

    [Test]
    public async Task Should_preserve_a_wholly_inside_out_record_when_cavity_and_enclosure_still_disagree()
    {
        var right = HollowBlock(20, [new(5, 5, 5)], [10]);
        var reversed = TurnSides(TurnSides(right, 0), 1);
        var body = BrepConverter.ToKernel(reversed, validateTopology: true);
        await Assert.That(SameSides(body, BrepConverter.ReadUnorientedKernel(reversed))).IsTrue();
        await Assert.That(body.GetVolume()).IsEqualTo(-7000d).Within(.007);
    }

    [Test]
    public async Task Should_identify_the_enclosure_by_adjacency_even_when_the_cavity_is_listed_first()
    {
        var right = HollowBlock(20, [new(5, 5, 5)], [10]);
        var wrong = TurnSides(right, 1);
        var material = wrong.Regions[1];
        var unordered = wrong with
        {
            Regions = wrong.Regions.SetItem(1, material with { Shells = [material.Shells[1], material.Shells[0]] }),
        };
        var body = BrepConverter.ToKernel(unordered);
        await Assert.That(body.GetOuterShells()[new(1)].Index).IsEqualTo(2);
        await Assert.That(body.GetVolume()).IsEqualTo(7000d).Within(.007);
        var imported = BrepConverter.ToRecord(body);
        await Assert.That(SameSides(BrepConverter.ToKernel(imported), BrepConverter.ToKernel(right))).IsTrue();
    }

    [Test]
    public async Task Should_leave_a_material_region_whose_enclosure_is_not_reachable_as_authored()
    {
        var wrong = TurnSides(HollowBlock(20, [new(5, 5, 5)], [10]), 1);
        var orphan = wrong with
        {
            Regions = wrong.Regions.SetItem(0, wrong.Regions[0] with { Shells = [] }),
        };
        var body = BrepConverter.ToKernel(orphan);
        await Assert.That(body.GetOuterShells().IsEmpty).IsTrue();
        await Assert.That(SameSides(body, BrepConverter.ReadUnorientedKernel(orphan))).IsTrue();
    }

    private static (int Faces, int Edges, int Vertices, int Regions, int Shells) Counts(Brep body) =>
        (body.Faces.Length, body.Edges.Length, body.Vertices.Length, body.Regions.Length, body.Shells.Length);

    private static bool SameSides(Brep first, Brep second)
    {
        if (first.Shells.Length != second.Shells.Length)
            return false;
        for (var i = 0; i < first.Shells.Length; i++)
        {
            var left = first.Shells[i];
            var right = second.Shells[i];
            if (left.Region != right.Region || !left.Faces.SequenceEqual(right.Faces))
                return false;
        }
        return true;
    }

    private static BrepRecord TurnSides(BrepRecord record, int materialPosition)
    {
        var index = record.Regions[1].Shells[materialPosition].Shell;
        var shell = record.Shells[index];
        var turned = shell with { Faces = [.. shell.Faces.Select(use => use with { IsReversed = !use.IsReversed })] };
        return record with { Shells = record.Shells.SetItem(index, turned) };
    }

    private static BrepRecord HollowBlock(double length, Point3d[] corners, double[] sizes)
    {
        var boxes = new List<Brep> { BrepPrimitives.CreateBox(Frame3d.Identity, length, 20, 20) };
        for (var i = 0; i < corners.Length; i++)
        {
            var corner = corners[i];
            var size = sizes[i];
            boxes.Add(BrepPrimitives.CreateBox(Frame3d.Identity.Translate(corner.OffsetFrom(default)), size, size, size));
        }
        var joined = BrepStitcher.OrientTrimmedSurfaces([.. boxes], unifyOnly: true).Body;
        var source = BrepConverter.ToRecordWithRadialUses(joined);
        var outside = source.Regions[0].Shells;
        var material = source.Regions[1];
        return source with
        {
            Regions =
            [
                source.Regions[0] with { Shells = [outside[0]] },
                material with { Shells = [material.Shells[0], .. outside.Skip(1)] },
                .. source.Regions.Skip(2).Select(region => region with { IsVoid = true }),
            ],
        };
    }
}
