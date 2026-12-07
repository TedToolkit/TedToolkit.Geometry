namespace TedToolkit.Geometry.Tests;

internal sealed class CoincidentLineEdgeContactsTests
{
    private const double Zone = 1e-5;

    [Test]
    [Arguments("parallel", 4, 1.5e-5, 1.5e-5, false)]
    [Arguments("crossing-reversed", 4, -1.5e-5, 1.5e-5, true)]
    [Arguments("indeterminate-ends", 3e-5, -1e-5, 1e-5, false)]
    [Arguments("one-end-outside", 4, -1.5e-5, 2.5e-5, false)]
    [Arguments("at-limit", 4, -2e-5, 2e-5, false)]
    public async Task Should_relate_only_lines_with_unambiguous_paired_ends(string key, double length,
        double startGap, double endGap, bool reversed)
    {
        var expected = (await SolidCoreReference.ReadObservations("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE"))[key][0] > 0;
        var first = MakeLine(default, new(length, 0, 0));
        var start = new Point3d(0, startGap, 0);
        var end = new Point3d(length, endGap, 0);
        var second = reversed ? MakeLine(end, start) : MakeLine(start, end);

        var edges = ProtoTopologyManager.FindCoincidentLineEdges(first, second);
        var exchanged = ProtoTopologyManager.FindCoincidentLineEdges(second, first);

        await Assert.That(edges.Count).IsEqualTo(expected ? 1 : 0);
        await Assert.That(exchanged.Count).IsEqualTo(edges.Count);
    }

    [Test]
    public async Task Should_suppress_a_crossing_only_for_the_two_paired_edge_interiors()
    {
        var first = MakeLine(default, new(4, 0, 0));
        var second = MakeLine(new(0, -1.5e-5, 0), new(4, 1.5e-5, 0));
        var graph = ProtoTopologyManager.IntersectBodyFaces(first, second, Zone, applyBooleanStripRules: true);
        var position = new Point3d(2, 0, 0);
        var a = new ProtoBoundaryContact(graph.First, new(position, 0, edge: new(0), edgeParameter: .5));
        var b = new ProtoBoundaryContact(graph.Second, new(position, 0, edge: new(0), edgeParameter: .5));

        await Assert.That(graph.Topology.FindOrAddIntersectionVertex(position, Zone, a, b).HasValue).IsFalse();
        await Assert.That(graph.Topology.FindOrAddIntersectionVertex(position, Zone, b, a).HasValue).IsFalse();
        var ordinary = ProtoTopologyManager.IntersectBodyFaces(first, second, Zone);
        await Assert.That(ordinary.Topology.FindOrAddIntersectionVertex(position, Zone, a, b).HasValue).IsTrue();
        var endA = new ProtoBoundaryContact(first, new(default, 0, vertex: new(0)));
        var endB = new ProtoBoundaryContact(second, new(new(0, -1.5e-5, 0), 0, vertex: new(0)));
        await Assert.That(graph.Topology.FindOrAddIntersectionVertex(new(0, -.75e-5, 0), Zone, endA, endB).HasValue).IsTrue();
    }

    private static Brep MakeLine(Point3d start, Point3d end) =>
        new([new(start) { Tolerance = Zone }, new(end) { Tolerance = Zone }],
            [new(new LineSegment3d(start, end), new(0, 1), new(0), new(1)) { Tolerance = Zone }],
            [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);
}
