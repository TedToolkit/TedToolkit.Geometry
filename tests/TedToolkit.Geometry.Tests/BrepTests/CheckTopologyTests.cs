namespace TedToolkit.Geometry.Tests;

internal sealed class CheckTopologyTests
{
    /// <summary>Compares shell reachability for disjoint faces, a shared vertex, coincident vertices and a wire bridge.</summary>
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    public async Task Should_match_native_face_shell_connectivity(int scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-shell-connectivity-{scenario}"];
        var body = MakeFacePair(scenario);
        var check = body.CheckTopology();

        await Assert.That(native[1]).IsEqualTo(4);
        await Assert.That(check.Length == 0).IsEqualTo(native[0] != 0);
        await Assert.That(check.Any(issue => issue.Kind == BrepTopologyIssueKind.DisconnectedShell))
            .IsEqualTo(native[2] < native[1]);
        if (native[2] < native[1])
            await Assert.That(check.Single()).IsEqualTo(new BrepTopologyIssue(
                BrepTopologyIssueKind.DisconnectedShell, BrepTopologyEntity.Shell, 0));
        else
            await Assert.That(check).IsEmpty();
    }

    /// <summary>Compares the checked wire, point, and loopless face shell cases with SolidCore.</summary>
    [Test]
    [Arguments(4, null)]
    [Arguments(5, BrepTopologyIssueKind.DisconnectedShell)]
    [Arguments(6, null)]
    [Arguments(7, BrepTopologyIssueKind.InvalidOwnership)]
    [Arguments(8, BrepTopologyIssueKind.MissingShellBoundary)]
    public async Task Should_check_the_other_shell_member_kinds(int scenario, BrepTopologyIssueKind? expected)
    {
        var native = (await CurvatureSampleReference.Read())[$"brep-shell-connectivity-{scenario}"];
        var body = scenario switch
        {
            4 or 5 => MakeWirePair(scenario == 4),
            6 or 7 => MakePointShells(scenario == 7),
            _ => MakeLooplessFace(),
        };
        var check = body.CheckTopology();

        // The native representation stores one seed per wire shell. Compare the walk
        // with the two wire members proposed for the same managed shell.
        var valid = scenario is 4 or 5 ? native[2] == native[1] : native[0] != 0;
        await Assert.That(check.Length == 0).IsEqualTo(valid);
        if (expected is { } kind)
        {
            var issue = check.Single();
            await Assert.That(issue.Kind).IsEqualTo(kind);
            await Assert.That(issue.Entity).IsEqualTo(BrepTopologyEntity.Shell);
        }
    }

    /// <summary>Checks that a single wire component cannot be split between two shell owners.</summary>
    [Test]
    public async Task Should_report_wire_ownership_across_a_shared_vertex()
    {
        var native = (await CurvatureSampleReference.Read())["brep-shell-connectivity-4"];
        var connected = MakeWirePair(connected: true);
        var split = new Brep(connected.Vertices.ToArray(), connected.Edges.ToArray(), [], [],
            [new(new(0), [], [new(0)]), new(new(0), [], [new(1)])], [new(true, [new(0), new(1)])]);

        await Assert.That(native[2]).IsEqualTo(2);
        await Assert.That(split.CheckTopology()).IsEquivalentTo([
            new BrepTopologyIssue(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Shell, 0),
            new BrepTopologyIssue(BrepTopologyIssueKind.InvalidOwnership, BrepTopologyEntity.Shell, 1),
        ]);
    }

    internal static Brep MakeFacePair(int scenario)
    {
        var source = BrepFaceLoopValidationTests.MakeFace(12);
        var offset = scenario is 1 or 2 ? 10 : 20;
        var translation = Transform3d.Identity.Translate(new(offset, offset, 0));
        var vertices = source.Vertices.ToArray().ToList();
        var remap = new BrepVertexId[vertices.Count];
        for (var i = 0; i < remap.Length; i++)
        {
            if (scenario == 1 && i == 0)
            {
                remap[i] = new(2);
                continue;
            }
            remap[i] = new(vertices.Count);
            var old = source.Vertices[i];
            vertices.Add(old with { Point = translation.Transform(old.Point) });
        }
        var edges = source.Edges.ToArray().ToList();
        foreach (var edge in source.Edges)
        {
            var start = remap[edge.StartVertex!.Value.Index];
            var end = remap[edge.EndVertex!.Value.Index];
            edges.Add(edge with { Curve = new LineSegment3d(vertices[start.Index].Point, vertices[end.Index].Point),
                StartVertex = start, EndVertex = end });
        }
        BrepEdgeId[] wires = [];
        if (scenario == 3)
        {
            wires = [new(edges.Count)];
            var b = remap[0];
            edges.Add(new(new LineSegment3d(vertices[2].Point, vertices[b.Index].Point), new(0, 1), new(2), b));
        }
        var loop = new BrepLoop(source.Loops[0].Edges.ToArray().Select(use => use with { Edge = new(use.Edge.Index + 4) }).ToArray());
        var face = new BrepFace(source.Faces[0].NurbsForm.Transform(translation), [new(1)]);
        var shell = new BrepShell(new(0), [new(new(0), false), new(new(0), true), new(new(1), false), new(new(1), true)], wires);
        return new([.. vertices], [.. edges], [source.Loops[0], loop], [source.Faces[0], face], [shell], source.Regions.ToArray());
    }

    private static Brep MakeWirePair(bool connected)
    {
        var vertices = Enumerable.Range(0, connected ? 3 : 4).Select(i => new BrepVertex(new(i, 0, 0))).ToArray();
        BrepEdge[] edges = [Wire(0, 1), connected ? Wire(1, 2) : Wire(2, 3)];
        return new(vertices, edges, [], [], [new(new(0), [], [new(0), new(1)])], [new(true, [new(0)])]);

        BrepEdge Wire(int a, int b) => new(new LineSegment3d(vertices[a].Point, vertices[b].Point), new(0, 1), new(a), new(b));
    }

    private static Brep MakePointShells(bool duplicated)
    {
        var shell = new BrepShell(new(0), [], [], new(0));
        return new([new(default)], [], [], [], duplicated ? [shell, shell] : [shell],
            [new(true, duplicated ? [new(0), new(1)] : [new(0)])]);
    }

    private static Brep MakeLooplessFace()
    {
        var source = BrepFaceLoopValidationTests.MakeFace(12);
        return new([], [], [], [source.Faces[0].WithLoops([])], source.Shells.ToArray(), source.Regions.ToArray());
    }
}
