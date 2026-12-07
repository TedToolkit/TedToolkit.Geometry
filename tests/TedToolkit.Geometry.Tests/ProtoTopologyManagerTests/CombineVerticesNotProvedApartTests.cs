namespace TedToolkit.Geometry.Tests;

internal sealed class CombineVerticesNotProvedApartTests
{
    /// <summary>Repeatedly visits inherited contact regions until all eligible vertices are combined.</summary>
    [Test]
    public async Task Should_follow_inherited_regions_to_a_fixed_point()
    {
        var manager = new ProtoTopologyManager(.001);
        ProtoVertexId Add(double x)
        {
            var point = new Point3d(x, 0, 0);
            var id = manager.AddVertex(point, 1e-6);
            manager.AddDefinition(id, new(point, 1e-6));
            return id;
        }
        var a = Add(0);
        var b = Add(.00035);
        var c = Add(.0007);
        var far = Add(.0018);
        manager.NoteRegion(a, ContactRegion3d.FromPoint(default, .00039));
        manager.NoteRegion(b, ContactRegion3d.FromCrossing(new(.00035, 0, 0), 1e-6, new(1, 0, 0), .001, (.0004, 0)));
        var guide = new Line3d(default, new(1, 0, 0));
        var left = manager.AddEdge(new(guide, new(0, .00035), a, b));
        var right = manager.AddEdge(new(guide, new(.00035, .0007), b, c));
        manager.CombineVerticesNotProvedApart();
        manager.CombineVerticesNotProvedApart();

        var expected = (await CurvatureSampleReference.Read())["proto-vertex-sweep"];
        await Assert.That(manager.VertexIds.Length).IsEqualTo((int)expected[0]);
        await Assert.That(manager.VertexIds.SequenceEqual([a, far])).IsEqualTo(expected[1] == 1);
        await Assert.That(manager.GetVertex(a).Position.X).IsEqualTo(expected[2]).Within(1e-18);
        await Assert.That(manager.GetDefinitions(a).Length).IsEqualTo((int)expected[3]);
        await Assert.That(manager.FindVertex(new(.00073, 0, 0), 1e-6) == a).IsEqualTo(expected[4] == 1);
        await Assert.That(manager.GetEdge(left).Start == a && manager.GetEdge(left).End == a).IsTrue();
        await Assert.That(manager.GetEdge(right).Start == a && manager.GetEdge(right).End == a).IsTrue();
    }
}
