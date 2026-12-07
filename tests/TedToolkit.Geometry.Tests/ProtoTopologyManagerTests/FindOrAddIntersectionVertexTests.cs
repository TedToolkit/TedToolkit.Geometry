namespace TedToolkit.Geometry.Tests;

internal sealed class FindOrAddIntersectionVertexTests
{
    /// <summary>Uses the curve crossing to bound the actual edge contact retained by the vertex.</summary>
    [Test]
    [Arguments(90d, false, false)]
    [Arguments(.16, false, true)]
    [Arguments(.16, true, false)]
    public async Task Should_retain_only_the_region_allowed_by_the_crossing(double angle, bool alongSeam, bool reaches)
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var cover = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 2, 2);
        var position = new Point3d(.5, 0, 0);
        var onEdge = new ProtoBoundaryContact(sheet, sheet.ClosestPointOnEdge(new(0), position)!.Value, alongSeam);
        var onFace = new ProtoBoundaryContact(cover, new(position, 0, face: new(0), surfaceParameters: new(.25, 0)));
        var (sin, cos) = Math.SinCos(angle * Math.PI / 180);
        var guide = new Line3d(position, new(cos, sin, 0));
        var manager = new ProtoTopologyManager(.001);

        var added = manager.FindOrAddIntersectionVertex(position, 1e-5, onEdge, onFace, (guide, 0));
        await Assert.That(added.HasValue && added.Value.IsNew).IsTrue();
        var id = added!.Value.Vertex;
        await Assert.That(manager.FindVertex(new(.5006, 0, 0), 1e-5) == id).IsEqualTo(reaches);
        await Assert.That(manager.FindVertex(new(.5006, .0002, 0), 1e-5)).IsNull();
        var repeated = manager.FindOrAddIntersectionVertex(position, 1e-5, onEdge, onFace, (guide, 0));
        await Assert.That(repeated.HasValue && repeated.Value.Vertex == id && !repeated.Value.IsNew).IsTrue();
        await Assert.That(manager.GetDefinitions(id).Length).IsEqualTo(1);
    }

    /// <summary>Ports the fixed vertex cases on both sides of the sum of their two zone tolerances.</summary>
    [Test]
    [Arguments(1.5e-5, true)]
    [Arguments(2.8e-5, false)]
    public async Task Should_match_fixed_vertex_admission(double separation, bool admitted)
    {
        var first = SheetWithVertexTolerance(0);
        var second = SheetWithVertexTolerance(separation);
        var a = first.GetVertex(new(0)).Point;
        var b = second.GetVertex(new(0)).Point;
        var manager = new ProtoTopologyManager(.001);
        var result = manager.FindOrAddIntersectionVertex(a.Midpoint(b), 2e-5,
            new(first, new(a, 0, vertex: new(0))), new(second, new(b, 0, vertex: new(0))));
        await Assert.That(result.HasValue && result.Value.IsNew).IsEqualTo(admitted);
        await Assert.That(manager.VertexIds.Length).IsEqualTo(admitted ? 1 : 0);

        static Brep SheetWithVertexTolerance(double height)
        {
            var sheet = BrepPrimitives.CreatePlanarRectangle(
                new PlanarSurface3d(new(0, 0, height), new(1, 0, 0), new(0, 1, 0)), new(0, 0, 1, 1));
            var vertices = sheet.Vertices.ToArray();
            vertices[0] = vertices[0] with { Tolerance = 1e-5 };
            return new(vertices, sheet.Edges.ToArray(), sheet.Loops.ToArray(), sheet.Faces.ToArray(),
                sheet.Shells.ToArray(), sheet.Regions.ToArray(), sheet.Tolerance);
        }
    }

    /// <summary>Compares reuse beyond the capture radius with the pinned native edge-face crossing path.</summary>
    [Test]
    [Arguments("transverse", .05, false, false)]
    [Arguments("swapped", .05, false, true)]
    [Arguments("tangent", .01, false, false)]
    [Arguments("bulge", 0d, true, false)]
    public async Task Should_reuse_a_vertex_only_when_the_whole_transverse_edge_stays_in_band(string name,
        double slope, bool bows, bool swap)
    {
        ICurve3d curve = bows ? new BSplineCurve(2, [default, new(.5, 0, .04), new(1, 0, 0)], [0, 0, 0, 1, 1, 1]) :
            new LineSegment3d(new(0, 0, -.5 * slope), new(1, 0, .5 * slope));
        var wire = Wire(curve, .006);
        var sheet = Sheet();
        var topology = new ProtoTopologyManager(.001, 1e-5);
        var a = Observe(topology, wire, sheet, bows ? .08 : .4, swap);
        var b = Observe(topology, wire, sheet, bows ? .92 : .6, swap);
        var row = (await CurvatureSampleReference.Read())[$"proto-edge-face-crossing-{name}"];

        await Assert.That(a.IsNew).IsEqualTo(row[0] == 1);
        await Assert.That(b.IsNew).IsEqualTo(row[1] == 1);
        await Assert.That(a.Vertex == b.Vertex).IsEqualTo(row[2] == 1);
        await Assert.That(topology.VertexIds.Length).IsEqualTo((int)row[3]);
        await Assert.That(topology.GetVertex(a.Vertex).Position.X).IsEqualTo(row[4]).Within(1e-12);
        await Assert.That(topology.GetVertex(b.Vertex).Position.X).IsEqualTo(row[5]).Within(1e-12);
        await Assert.That(topology.GetDefinitions(a.Vertex).Length).IsEqualTo((int)row[6]);
    }

    /// <summary>Checks that a distant capture requires the same face, a UV witness, and a fit within the local tolerance cap.</summary>
    [Test]
    [Arguments("face")]
    [Arguments("uv")]
    [Arguments("cap")]
    public async Task Should_keep_distinct_crossings_when_the_contact_evidence_is_insufficient(string reason)
    {
        var capped = reason == "cap";
        var curve = new LineSegment3d(new(0, 0, capped ? -.014 : -.025), new(1, 0, capped ? .036 : .025));
        var wire = Wire(curve, capped ? 1e-5 : .006);
        var sheet = Sheet();
        var topology = new ProtoTopologyManager(.001, 1e-5);
        var a = Observe(topology, wire, sheet, capped ? .49 : .4, false);

        var b = Observe(topology, wire, reason == "face" ? Sheet() : sheet, capped ? .51 : .6, false, hasUv: reason != "uv");

        await Assert.That(b.IsNew).IsTrue();
        await Assert.That(a.Vertex != b.Vertex).IsTrue();
    }

    /// <summary>Keeps the closer ordinary capture when a farther vertex is certified to hold the crossing too.</summary>
    [Test]
    public async Task Should_choose_the_nearer_vertex_across_both_admission_paths()
    {
        var wire = Wire(new LineSegment3d(new(0, 0, -.025), new(1, 0, .025)), .006);
        var sheet = Sheet();
        var topology = new ProtoTopologyManager(.001, 1e-5);
        var a = Observe(topology, wire, sheet, .4, false);
        var nearer = topology.AddVertex(new(.6000001, 0, .0025), 1e-5);

        var b = Observe(topology, wire, sheet, .6, false);

        await Assert.That(b.Vertex).IsEqualTo(nearer);
        await Assert.That(a.Vertex != nearer).IsTrue();
    }

    [Test]
    public async Task Should_store_distinct_section_stations_inside_a_shared_contact_region()
    {
        var first = Wire(new LineSegment3d(default, new(1, 0, 0)), 1e-5);
        var second = Wire(new LineSegment3d(default, new(1, 0, 0)), 1e-5);
        var guide = new Line3d(default, new(1, 0, 0));
        var graph = new ProtoTopologyManager(.01, 1e-5);
        var a = Place(.5);
        var b = Place(.504);
        var repeated = Place(.504);
        await Assert.That(b.Vertex).IsEqualTo(a.Vertex);
        await Assert.That(b.Definition).IsNotEqualTo(a.Definition);
        await Assert.That(repeated.Definition).IsEqualTo(b.Definition);
        await Assert.That(graph.GetDefinitions(a.Vertex).Length).IsEqualTo(2);
        await Assert.That(graph.GetDefinitions(b.Vertex)[b.Definition].Second!.Value.Witness.EdgeParameter).IsEqualTo(.504);

        (ProtoVertexId Vertex, bool IsNew, int Definition) Place(double t)
        {
            var p = guide.Evaluate(t);
            var witness = new BrepClosestPoint(p, 0, edge: new(0), edgeParameter: t);
            return graph.FindOrAddIntersectionVertex(p, 1e-5, new(first, witness), new(second, witness), (guide, t))!.Value;
        }
    }

    private static Brep Wire(ICurve3d curve, double tolerance) =>
        new([], [new BrepEdge(curve, new(0, 1), null, null) { Tolerance = tolerance }], [], [], [], []);

    private static Brep Sheet() =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)), new(-1, -1, 2, 1));

    private static (ProtoVertexId Vertex, bool IsNew) Observe(ProtoTopologyManager topology, Brep wire, Brep sheet,
        double parameter, bool swap, bool hasUv = true)
    {
        var point = wire.GetEdge(new(0)).Curve.Evaluate(parameter);
        var foot = new Point3d(point.X, point.Y, 0);
        var gap = Math.Abs(point.Z);
        var edge = new ProtoBoundaryContact(wire, new(point, gap, edge: new(0), edgeParameter: parameter),
            SourceTolerance: 1e-5);
        var face = new ProtoBoundaryContact(sheet, new(foot, gap, face: new(0), surfaceParameters: hasUv ? new(point.X, point.Y) : null));
        var result = topology.FindOrAddIntersectionVertex(point.Midpoint(foot), 1e-5, swap ? face : edge, swap ? edge : face)!.Value;
        return (result.Vertex, result.IsNew);
    }
}
