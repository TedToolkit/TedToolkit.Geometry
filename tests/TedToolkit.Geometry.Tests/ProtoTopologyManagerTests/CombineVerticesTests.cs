namespace TedToolkit.Geometry.Tests;

internal sealed class CombineVerticesTests
{
    /// <summary>Preserves the weighted placement, absorbed points, definitions and both uses of a resulting loop.</summary>
    [Test]
    public async Task Should_repoint_incident_edges_and_cover_absorbed_points()
    {
        var manager = new ProtoTopologyManager(.001);
        var survivor = manager.AddVertex(new(1e-5, 0, 0), 1e-5);
        manager.AddDefinition(survivor, new(default, 1e-5));
        manager.AddDefinition(survivor, new(new(2e-5, 0, 0), 1e-5));
        var removed = manager.AddVertex(new(1e-4, 0, 0), 2e-5);
        manager.AddDefinition(removed, new(new(1e-4, 0, 0), 2e-5));
        var far = manager.AddVertex(new(.003, 0, 0), 1e-5);
        manager.AddDefinition(far, new(new(.003, 0, 0), 1e-5));
        manager.AbsorbPoints(removed, [new(6e-4, 0, 0)], complete: false);
        var guide = new Line3d(default, new(1, 0, 0));
        var loop = manager.AddEdge(new(guide, new(1e-5, 1e-4), survivor, removed));
        var outgoing = manager.AddEdge(new(guide, new(1e-4, .003), removed, far));

        manager.CombineVertices(survivor, removed);

        var expected = (await CurvatureSampleReference.Read())["proto-vertex-combine"];
        var state = manager.GetVertex(survivor);
        await Assert.That(manager.VertexIds.Length).IsEqualTo((int)expected[0]);
        await Assert.That(state.Position.X).IsEqualTo(expected[1]).Within(1e-18);
        await Assert.That(state.Tolerance).IsEqualTo(expected[2]).Within(1e-17);
        await Assert.That(state.Tolerance >= .0006 - state.Position.X).IsTrue();
        await Assert.That(state.AbsorptionIsIncomplete).IsEqualTo(expected[3] == 1);
        await Assert.That(manager.GetDefinitions(survivor).Length).IsEqualTo((int)expected[4]);
        await Assert.That(manager.GetIncidentEdges(survivor).Length).IsEqualTo((int)expected[5]);
        await Assert.That(manager.GetEdge(loop).Start == survivor && manager.GetEdge(loop).End == survivor).IsEqualTo(expected[6] == 1);
        await Assert.That(manager.GetEdge(outgoing).Start == survivor && manager.GetEdge(outgoing).End == far).IsEqualTo(expected[7] == 1);
        Action readRemoved = () => manager.GetVertex(removed);
        await Assert.That(readRemoved).Throws<ArgumentOutOfRangeException>();

        manager.RemoveEdge(loop);
        await Assert.That(manager.GetIncidentEdges(survivor).SequenceEqual([outgoing])).IsTrue();
        await Assert.That(manager.GetIncidentEdges(far).SequenceEqual([outgoing])).IsTrue();
    }

    /// <summary>Transfers a crossing region even when the surviving vertex remains at its former position.</summary>
    [Test]
    public async Task Should_keep_the_removed_vertex_contact_region()
    {
        var manager = new ProtoTopologyManager(.001);
        var survivor = manager.AddVertex(default, 1e-6);
        manager.AddDefinition(survivor, new(default, 1e-6));
        var removed = manager.AddVertex(new(1e-4, 0, 0), 1e-6);
        manager.NoteRegion(removed, ContactRegion3d.FromCrossing(new(1e-4, 0, 0), 1e-6, new(1, 0, 0), .001, (4e-4, 0)));

        manager.CombineVertices(survivor, removed);

        var expected = (await CurvatureSampleReference.Read())["proto-vertex-transfer"];
        await Assert.That(manager.FindVertex(new(4.5e-4, 0, 0), 1e-6) == survivor).IsEqualTo(expected[0] == 1);
        await Assert.That(manager.FindVertex(new(4.5e-4, 1e-4, 0), 1e-6).HasValue).IsEqualTo(expected[1] == 1);
        await Assert.That(manager.GetVertex(survivor).Position.X).IsEqualTo(expected[2]);
    }
}
