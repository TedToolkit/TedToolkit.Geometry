namespace TedToolkit.Geometry.Tests;

internal sealed class PlaceOnThreeSurfacesTests
{
    /// <summary>Compares the placement and displacement with the pinned definition on three analytic supports.</summary>
    [Test]
    [Arguments("planes")]
    [Arguments("swapped")]
    [Arguments("too-far")]
    [Arguments("already-there")]
    [Arguments("parallel")]
    [Arguments("sphere")]
    [Arguments("cylinder")]
    [Arguments("cone")]
    public async Task Should_match_analytic_corner_placement(string name)
    {
        var (wall, edgeId, cut, intersection) = CreateBodies(name);
        var seed = name == "already-there" ? intersection : intersection.Along(new(1e-6, 2e-6, -5e-6), 1);
        var tolerance = name == "too-far" ? 1e-7 : 1e-4;
        var edge = wall.GetEdge(edgeId);
        var onEdge = new ProtoBoundaryContact(wall, new(intersection, 0, edge: edgeId, edgeParameter: edge.Interval.Midpoint));
        var onFace = new ProtoBoundaryContact(cut, new(intersection, 0, face: new(0), surfaceParameters: default(Point2d)));
        var manager = new ProtoTopologyManager(.001);
        var vertex = manager.AddVertex(seed, tolerance);
        manager.AddDefinition(vertex, name == "swapped"
            ? new(seed, tolerance, onFace, onEdge) : new(seed, tolerance, onEdge, onFace));

        var moved = manager.PlaceOnThreeSurfaces(vertex, 0);

        var native = (await CurvatureSampleReference.Read())[$"proto-placement-{name}"];
        var stored = manager.GetDefinitions(vertex)[0].Position;
        var shift = stored.OffsetFrom(seed);
        await Assert.That(moved).IsEqualTo(native[0] == 1);
        await Assert.That(shift.X).IsEqualTo(native[1]).Within(2e-14);
        await Assert.That(shift.Y).IsEqualTo(native[2]).Within(2e-14);
        await Assert.That(shift.Z).IsEqualTo(native[3]).Within(2e-14);
        await Assert.That(manager.GetVertex(vertex).Position).IsEqualTo(stored);
        await Assert.That(manager.PlaceOnThreeSurfaces(vertex, 0)).IsFalse();
    }

    /// <summary>Moves the common proto vertex by its definition's share and keeps covering an absorbed point.</summary>
    [Test]
    public async Task Should_update_the_average_placement_and_absorbed_tolerance()
    {
        var (wall, edge, cut, intersection) = CreateBodies("planes");
        var seed = intersection.Along(new(0, 0, -1), 5e-5);
        var second = intersection.Along(new(0, 0, 1), 3e-5);
        var absorbed = intersection.Along(new(0, 0, -1), .001);
        var manager = new ProtoTopologyManager(.001);
        var id = manager.AddVertex(seed, 1e-4);
        manager.AddDefinition(id, new(seed, 1e-4,
            new(wall, new(intersection, 0, edge: edge, edgeParameter: wall.GetEdge(edge).Interval.Midpoint)),
            new(cut, new(intersection, 0, face: new(0)))));
        manager.AddDefinition(id, new(second, 1e-4));
        manager.AbsorbPoints(id, [absorbed], complete: true);
        await Assert.That(manager.PlaceOnThreeSurfaces(id, 0)).IsTrue();
        var expected = intersection.Midpoint(second);
        var actual = manager.GetVertex(id);
        await Assert.That(actual.Position.OffsetFrom(expected).Length).IsEqualTo(0).Within(1e-14);
        await Assert.That(actual.Tolerance >= actual.Position.OffsetFrom(absorbed).Length).IsTrue();
        await Assert.That(actual.AbsorptionIsIncomplete).IsFalse();
    }

    private static (Brep Wall, BrepEdgeId Edge, Brep Cut, Point3d Intersection) CreateBodies(string name)
    {
        if (name is "cylinder" or "cone")
        {
            var radial = name == "cylinder" ? BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 4)
                : BrepPrimitives.CreateCone(Frame3d.Identity, 2, 1, 4);
            var rim = Enumerable.Range(0, radial.Edges.Length).Select(i => new BrepEdgeId(i)).First(id =>
            {
                var edge = radial.GetEdge(id);
                var a = edge.Curve.Evaluate(edge.Interval.Evaluate(.25));
                var b = edge.Curve.Evaluate(edge.Interval.Evaluate(.5));
                return Math.Abs(a.Z) < 1e-10 && Math.Abs(b.Z) < 1e-10 && a.OffsetFrom(b).Length > .5;
            });
            return (radial, rim, Plane(default, vertical: true), new(2, 0, 0));
        }

        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4);
        var vertical = Enumerable.Range(0, box.Edges.Length).Select(i => new BrepEdgeId(i)).First(id =>
        {
            var edge = box.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max);
            return Math.Abs(a.Z - b.Z) > 1 && a.X == b.X && a.Y == b.Y;
        });
        var selected = box.GetEdge(vertical);
        var at = selected.Curve.Evaluate(selected.Interval.Midpoint);
        if (name == "sphere")
        {
            var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity.Translate(at.OffsetFrom(default).Add(new(.2, 0, -.5))), .5);
            return (box, vertical, sphere, at.Along(new(0, 0, 1), Math.Sqrt(.25 - .04) - .5));
        }
        return (box, vertical, Plane(at, vertical: name == "parallel"), at);
    }

    private static Brep Plane(Point3d origin, bool vertical) =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(origin, new(1, 0, 0), vertical ? new(0, 0, 1) : new(0, 1, 0)),
            new(-2, -2, 2, 2));
}
