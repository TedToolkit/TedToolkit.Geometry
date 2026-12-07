using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class CheckShellWallRoomTests
{
    /// <summary>Compares the cavity witness of an open block with the pinned search and its analytic clearance.</summary>
    [Test]
    public async Task Should_certify_room_for_an_open_block_near_its_half_width()
    {
        var box = Box();
        var top = Enumerable.Range(0, box.Faces.Length).Select(i => new BrepFaceId(i))
            .Single(face => box.GetFaceBounds(face, modelTolerance: 0) is { } bounds &&
                Math.Abs(bounds.Min.Z - 20) < 1e-10 && Math.Abs(bounds.Max.Z - 20) < 1e-10);
        var record = BrepConverter.ToRecord(box);
        var reference = await Native();
        const double wall = 9.9;
        var found = BrepOperations.CheckShellWallRoom(record, wall, [top]);

        await Assert.That((int)found.Status).IsEqualTo((int)reference["open-block-room"][0]);
        var center = found.Center!.Value;
        var exact = new[] { center.X, 20 - center.X, center.Y, 20 - center.Y, center.Z }.Min();
        await Assert.That(found.Clearance).IsGreaterThan(wall);
        await Assert.That(found.Clearance).IsLessThanOrEqualTo(exact + 1e-12);
        await Assert.That(center.Z).IsLessThan(20);
        await Assert.That(found.EntryGap).IsGreaterThan(0);
        await Assert.That(found.EntryGap).IsLessThan(1e-8);
        await Assert.That((int)box.CheckShellWallRoom(10.5, [top]).Status)
            .IsEqualTo((int)reference["open-block-no-witness"][0]);
    }

    /// <summary>Checks the distance lower bound for a spherical solid and the refusal above its radius.</summary>
    [Test]
    public async Task Should_find_room_inside_a_ball_only_below_its_radius()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 10);
        var reference = await Native();
        var found = sphere.CheckShellWallRoom(9);
        await Assert.That((int)found.Status).IsEqualTo((int)reference["ball-room"][0]);
        var exact = 10 - found.Center!.Value.OffsetFrom(default).Length;
        await Assert.That(found.Clearance).IsGreaterThan(9);
        await Assert.That(found.Clearance).IsLessThanOrEqualTo(exact + 1e-12);
        await Assert.That((int)sphere.CheckShellWallRoom(10.5).Status).IsEqualTo((int)reference["ball-no-witness"][0]);
    }

    /// <summary>Distinguishes a body with all faces open from an inconclusive witness search.</summary>
    [Test]
    public async Task Should_report_no_walls_with_every_face_open()
    {
        var box = Box();
        var open = Enumerable.Range(0, box.Faces.Length).Select(i => new BrepFaceId(i)).ToArray();
        var result = box.CheckShellWallRoom(50, open);
        await Assert.That((int)result.Status).IsEqualTo((int)(await Native())["all-open"][0]);
        await Assert.That(result.Center).IsNull();
    }

    /// <summary>Refuses invalid thickness, open sheets and inward orientation before accepting a clearance witness.</summary>
    [Test]
    public async Task Should_refuse_invalid_shell_inputs()
    {
        var box = Box();
        var reference = (await Native())["invalid"];
        await Assert.That(reference).IsEquivalentTo([1d, 1d, 1d]);
        await Assert.That(() => box.CheckShellWallRoom(-1)).Throws<ArgumentOutOfRangeException>();
        var sheet = BrepPrimitives.CreateSurfaceSheet(box.Faces[0].Surface);
        await Assert.That(() => sheet.CheckShellWallRoom(1)).Throws<ArgumentException>();
        var shells = box.Shells.ToArray().Select(shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Select(face => face with { IsReversed = !face.IsReversed }).ToArray())).ToArray();
        var reversed = new Brep(box.Vertices.ToArray(), box.Edges.ToArray(), box.Loops.ToArray(), box.Faces.ToArray(),
            shells, box.Regions.ToArray());
        await Assert.That(() => reversed.CheckShellWallRoom(15)).Throws<ArgumentException>();
        await Assert.That(() => box.CheckShellWallRoom(1, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static Brep Box() => BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 20);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("wall_room", "TEDTOOLKIT_WALL_ROOM_REFERENCE");
}
