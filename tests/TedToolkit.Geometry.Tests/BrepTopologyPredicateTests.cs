namespace TedToolkit.Geometry.Tests;

internal sealed class BrepTopologyPredicateTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    public async Task Should_match_the_native_body_and_shell_predicates(int index)
    {
        var native = (await CurvatureSampleReference.Read())["brep-topology-predicates"];
        var offset = 7 * index;
        var body = index switch
        {
            0 => new Brep([], [], [], [], [], [new(true, [])]),
            1 => CreateWire(),
            2 => BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2),
            3 => BrepRadialSectorTests.JoinedSheets([new(0, 1, 0)]),
            4 => BrepRadialSectorTests.JoinedSheets([new(0, 1, 0), new(0, 0, 1)]),
            5 => FlipSecondFace(BrepRadialSectorTests.JoinedSheets([new(0, 1, 0), new(0, 0, 1)])),
            _ => BrepRadialSectorTests.JoinedSheets([new(0, 1, 0), new(0, 0, 1), new(0, -1, 0)]),
        };
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[offset] != 0);
        await Assert.That(body.IsClosedManifold).IsEqualTo(native[offset + 1] != 0);
        await Assert.That(body.IsClosedTouchingSolids).IsEqualTo(native[offset + 2] != 0);
        await Assert.That(body.IsSheet).IsEqualTo(native[offset + 3] != 0);
        await Assert.That(body.IsOrientedSheet).IsEqualTo(native[offset + 4] != 0);
        var shellIds = Enumerable.Range(0, body.Shells.Length).Select(i => new BrepShellId(i)).ToArray();
        await Assert.That(shellIds.Count(body.IsClosedShell)).IsEqualTo((int)native[offset + 5]);
        await Assert.That(shellIds.Sum(id => body.GetMatedShells(id).Length)).IsEqualTo((int)native[offset + 6]);
        if (index == 2)
        {
            await Assert.That(body.GetMatedShells(new(0))).IsEquivalentTo(new[] { new BrepShellId(1) });
            await Assert.That(body.GetMatedShells(new(1))).IsEquivalentTo(new[] { new BrepShellId(0) });
        }
    }

    [Test]
    public async Task Should_distinguish_closed_geometry_from_regions_and_isolated_shell_vertices()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 2, 2);
        var shells = box.Shells.ToArray().Select(shell => new BrepShell(new(0), shell.Faces.ToArray())).ToArray();
        var body = new Brep(box.Vertices.ToArray(), box.Edges.ToArray(), box.Loops.ToArray(), box.Faces.ToArray(),
            shells, [new(true, [new(0), new(1)])]);
        await Assert.That(body.IsClosedManifold).IsTrue();
        await Assert.That(body.IsManifoldSolid).IsFalse();
        await Assert.That(body.IsClosedTouchingSolids).IsFalse();

        var point = new Brep([new(default)], [], [], [], [new(new(0), [], null, new(0))], [new(true, [new(0)])]);
        await Assert.That(point.IsClosedManifold).IsFalse();
        await Assert.That(point.IsSheet).IsFalse();
        await Assert.That(point.GetMatedShells(new(0))).IsEmpty();
    }

    [Test]
    public async Task Should_recognize_two_closed_solids_sharing_a_nonmanifold_edge()
    {
        var native = (await CurvatureSampleReference.Read())["brep-touching-closure"];
        var a = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var b = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(1, 1, 0)), 1, 1, 1);
        var result = BrepStitcher.StitchAdvanced([a, b], 1e-4, new(SplitEdgesAtVertices: false, ManifoldOnly: false));
        var body = result.Body;
        var most = Enumerable.Range(0, body.Edges.Length).Max(i => body.GetRadialEdgeUses(new(i)).Length);
        await Assert.That(result.StitchedEdgeCount).IsEqualTo(1);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[0] != 0);
        await Assert.That(body.IsClosedManifold).IsEqualTo(native[1] != 0);
        await Assert.That(body.IsClosedTouchingSolids).IsEqualTo(native[2] != 0);
        await Assert.That(most).IsEqualTo((int)native[3]);
    }

    private static Brep CreateWire() =>
        new([new(default), new(new(1, 0, 0))], [new(new LineSegment3d(default, new(1, 0, 0)), new(0, 1), new(0), new(1))],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);

    private static Brep FlipSecondFace(Brep body)
    {
        var faces = body.Faces.ToArray();
        faces[1] = faces[1].WithLoops(faces[1].Loops.ToArray(), firstSideIsReversed: true);
        var sides = body.Shells[0].Faces.ToArray();
        (sides[2], sides[3]) = (sides[3], sides[2]);
        return new(body.Vertices.ToArray(), body.Edges.ToArray(), body.Loops.ToArray(), faces,
            [new(new(0), sides)], body.Regions.ToArray());
    }
}
