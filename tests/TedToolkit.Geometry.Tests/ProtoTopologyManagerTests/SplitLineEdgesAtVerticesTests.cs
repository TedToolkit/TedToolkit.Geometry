namespace TedToolkit.Geometry.Tests;

internal sealed class SplitLineEdgesAtVerticesTests
{
    private const double Zone = 1e-5;
    private const double TiltedCubeGap = 1.5e-5;

    [Test]
    [Arguments(0, 1, false)]
    [Arguments(1.5e-5, 1, true)]
    [Arguments(2e-5, 1, false)]
    [Arguments(1.5e-5, 3e-6, false)]
    public async Task Should_split_only_a_near_miss_in_the_open_line(double distance, double station, bool splits)
    {
        var (source, target, vertex, line) = MakeOperands(distance, station);

        var result = ProtoTopologyManager.SplitLineEdgesAtVertices(source, target);

        var count = splits ? 1 : 0;
        await Assert.That(result.RelatedVertices.Count).IsEqualTo(count);
        await Assert.That(result.Body.Edges.Length).IsEqualTo(target.Edges.Length + count);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo(target.Vertices.Length + count);
        await Assert.That(result.Body.CheckTopology()).IsEmpty();
        if (splits)
        {
            var pair = result.RelatedVertices.Single();
            await Assert.That(pair.Source).IsEqualTo(vertex);
            await Assert.That(result.Body.GetVertex(pair.Split).Point).IsEqualTo(new Point3d(0, station, 0));
            var pieces = result.EdgePieces[line];
            await Assert.That(pieces.Length).IsEqualTo(2);
            await Assert.That(pieces[0]).IsEqualTo(line);
            await Assert.That(result.Body.GetEdge(pieces[0]).Interval.Max).IsEqualTo(result.Body.GetEdge(pieces[1]).Interval.Min);
            await Assert.That(ReferenceEquals(target.GetEdge(line).Curve, result.Body.GetEdge(pieces[1]).Curve)).IsTrue();
        }
        else
            await Assert.That(ReferenceEquals(result.Body, target)).IsTrue();
    }

    [Test]
    public async Task Should_publish_the_presplit_vertex_pair_and_keep_the_edge_origin()
    {
        var (source, target, vertex, line) = MakeOperands(1.5e-5, 1);
        var graph = ProtoTopologyManager.IntersectBodyFaces(source, target, 1e-5, applyBooleanStripRules: true);
        var child = new BrepEdgeId(target.Edges.Length);
        var split = new BrepVertexId(target.Vertices.Length);
        var imprint = graph.Topology.ImprintFaceSections(graph.Second, [], trackProvenance: true);

        await Assert.That(graph.Second.GetVertex(split).Point).IsEqualTo(new Point3d(0, 1, 0));
        await Assert.That(imprint.Edits!.GetEdgeSource(child.Index)).IsEqualTo(line.Index);
        var published = graph.Topology.VertexIds.ToArray().Any(id => graph.Topology.GetDefinitions(id).ToArray().Any(definition =>
            definition.First?.Witness.Vertex == vertex && definition.Second?.Witness.Vertex == split));
        await Assert.That(published).IsTrue();
    }

    [Test]
    public async Task Should_omit_a_section_covered_by_the_related_vertex_pair()
    {
        // The bottom station of the tilted cubes in wr_619_union_solid_leak.rs.
        var (first, second, origin) = MakeTiltedCubes();
        var graph = ProtoTopologyManager.IntersectBodyFaces(first, second, Zone, applyBooleanStripRules: true);
        var exit = new Point3d(origin.X - .1 * TiltedCubeGap, 20, 0);
        var section = graph.Edges.Single(id =>
        {
            var edge = graph.Topology.GetEdge(id);
            var a = edge.Curve.Evaluate(edge.Interval.Min);
            var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
            return edge.Definition?.Sources?.First.Witness.Edge is not null &&
                (Near(a, origin) && Near(b, exit) || Near(a, exit) && Near(b, origin));
        });

        var result = graph.Topology.ImprintFaceSections(graph.First, [section]);

        await Assert.That(result.Edges.ContainsKey((section, false))).IsFalse();
        await Assert.That(result.Body.CheckBrep(BrepValidationLevel.Geometry).IsValid).IsTrue();
        await Assert.That(result.Body.GetVertex(new(first.Vertices.Length)).Tolerance).IsEqualTo(Zone);

        static bool Near(Point3d a, Point3d b) => a.OffsetFrom(b).Length <= 1e-10;
    }

    [Test]
    [Arguments("wr619-cap-bottom", 0)]
    [Arguments("wr619-cap-top", 1)]
    public async Task Should_keep_the_full_certified_line_run_on_both_caps(string key, int cap)
    {
        var (first, second, _) = MakeTiltedCubes();
        var graph = ProtoTopologyManager.IntersectBodyFaces(first, second, Zone, applyBooleanStripRules: true);
        var face = new BrepFaceId(cap);
        var matched = ProtoTopologyManager.FindCoincidentLineEdges(graph.First, graph.Second);
        var section = graph.Edges.Single(id => graph.Topology.GetEdge(id).Definition?.Sources is { } sources &&
            sources.First.Witness.Face == face && sources.Second.Witness.Face == face &&
            sources.First.Witness.Edge is { } a && sources.Second.Witness.Edge is { } b && matched.Contains((a, b)));
        var left = graph.Topology.ImprintFaceSections(graph.First, [section]);
        var right = graph.Topology.ImprintFaceSections(graph.Second, [section]);
        var expected = (await SolidCoreReference.ReadObservations("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE"))[key];

        await Assert.That(Length(left.Body.GetEdge(left.Edges[(section, false)]))).IsEqualTo(expected[0]).Within(1e-10);
        await Assert.That(Length(right.Body.GetEdge(right.Edges[(section, true)]))).IsEqualTo(expected[1]).Within(1e-10);

        static double Length(BrepEdge edge) => edge.Curve.Evaluate(edge.Interval.Min)
            .OffsetFrom(edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)).Length;
    }

    [Test]
    public async Task Should_complete_the_open_strip_with_the_line_between_its_paired_corners()
    {
        var (first, second, _) = MakeTiltedCubes();
        var graph = ProtoTopologyManager.IntersectBodyFaces(first, second, Zone, applyBooleanStripRules: true);
        var section = graph.Edges.Single(id => graph.Topology.GetEdge(id).Definition?.Sources is
            { First.Witness.Edge: not null, Second.IsOnFace: true });
        var result = Brep.ClassifyBooleanFaces(graph, Zone);
        var edge = result.First.Body.GetEdge(result.First.Imprint.Edges[(section, false)]);
        var expected = (await SolidCoreReference.ReadObservations("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE"))["wr619-vertical-outer"];
        var a = edge.Curve.Evaluate(edge.Interval.Min);
        var b = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        if (a.Z > b.Z)
            (a, b) = (b, a);

        await Assert.That(a.OffsetFrom(new Point3d(expected[0], expected[1], expected[2])).Length).IsLessThanOrEqualTo(1e-10);
        await Assert.That(b.OffsetFrom(new Point3d(expected[3], expected[4], expected[5])).Length).IsLessThanOrEqualTo(1e-10);
        await Assert.That(result.Second.Imprint.Edges.ContainsKey((section, true))).IsTrue();
        await Assert.That(result.First.Locations.Contains(BooleanFaceLocation.Inside)).IsTrue();
        await Assert.That(result.Second.Locations.Contains(BooleanFaceLocation.Inside)).IsTrue();
    }

    [Test]
    public async Task Should_imprint_the_tilted_cubes_vertical_section_within_the_stored_zones()
    {
        var (first, second, _) = MakeTiltedCubes();
        var graph = ProtoTopologyManager.IntersectBodyFaces(first, second, Zone, applyBooleanStripRules: true);
        var section = FindVerticalSection(graph);
        var expected = (await SolidCoreReference.ReadObservations("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE"))["wr619-vertical"];

        var imprint = graph.Topology.ImprintFaceSections(graph.First, [section]);
        var opposing = graph.Topology.ImprintFaceSections(graph.Second, [section]);
        var edge = imprint.Body.GetEdge(imprint.Edges[(section, false)]);

        await Assert.That(imprint.Body.Faces.Length).IsEqualTo(first.Faces.Length + 1);
        await Assert.That(opposing.Body.Faces.Length).IsEqualTo(second.Faces.Length + 1);
        await Assert.That(opposing.Edges.ContainsKey((section, true))).IsTrue();
        await Assert.That(imprint.Body.CheckTopology()).IsEmpty();
        await Assert.That(edge.Tolerance).IsEqualTo(Zone);
        var start = edge.Curve.Evaluate(edge.Interval.Min);
        var end = edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left);
        if (start.Z > end.Z)
            (start, end) = (end, start);
        await Assert.That(start.OffsetFrom(new Point3d(expected[0], expected[1], expected[2])).Length).IsLessThanOrEqualTo(1e-10);
        await Assert.That(end.OffsetFrom(new Point3d(expected[3], expected[4], expected[5])).Length).IsLessThanOrEqualTo(1e-10);
    }

    [Test]
    public async Task Should_refuse_a_section_whose_lift_leaves_the_zone_between_fitted_endpoints()
    {
        var (first, second, _) = MakeTiltedCubes();
        var graph = ProtoTopologyManager.IntersectBodyFaces(first, second, Zone, applyBooleanStripRules: true);
        var section = graph.Topology.GetEdge(FindVerticalSection(graph));
        var definition = section.Definition!.Value;
        var face = definition.Sources!.Value.First.Witness.Face!.Value;
        var trims = graph.Topology.ImprintBoundaryAndFaceVertices(graph.First, default);
        var start = trims.Vertices[new(section.Start!.Value, section.StartDefinition!.Value, false)];
        var end = trims.Vertices[new(section.End!.Value, section.EndDefinition!.Value, false)];
        var a = section.Curve.Evaluate(section.Interval.Min);
        var b = section.Curve.Evaluate(section.Interval.Max, SplineKnotSide.Left);
        var mid = a.Midpoint(b).Along(new(0, 1, 0), 8 * Zone);
        var guide = new BSplineCurve(2, [a, mid, b], [0, 0, 0, 1, 1, 1]).Reparameterize(section.Interval);
        var inconsistent = new BrepEdge(guide, section.Interval, start, end) { Tolerance = Zone };

        Action run = () => trims.Body.InsertFaceSection(face, inconsistent, (ICurve3d)definition.FirstTrim!, Zone,
            default, fitSectionEndpoints: true);

        await Assert.That(run).Throws<NotSupportedException>();
    }

    [Test]
    public async Task Should_join_the_tilted_cubes_as_one_valid_solid()
    {
        var (first, second, _) = MakeTiltedCubes();
        var (record, observations) = await SolidCoreReference.ReadRecord("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE", "wr619-union");
        var expected = observations["wr619-union"];

        var result = Brep.Boolean(first, second, BrepBooleanOperation.Union, Zone);

        await Assert.That(record.GetProperty("accepted").GetBoolean()).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
        await Assert.That(result.CheckBrep(BrepValidationLevel.Full).IsValid).IsEqualTo(expected[0] > 0);
        await Assert.That(result.GetVolume()).IsEqualTo(expected[1]).Within(1e-10);
        await Assert.That(result.Regions.ToArray().Count(region => !region.IsVoid)).IsEqualTo((int)expected[2]);
        await Assert.That(result.Faces.Length).IsEqualTo((int)expected[3]);
        await Assert.That(result.Vertices.Length).IsEqualTo((int)expected[4]);
        await Assert.That(result.Edges.Length).IsEqualTo((int)expected[5]);
    }

    [Test]
    public async Task Should_refuse_the_swapped_tilted_union_for_incorrect_radial_order()
    {
        var (first, second, _) = MakeTiltedCubes();
        var (record, _) = await SolidCoreReference.ReadRecord("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE", "wr619-union-swapped");
        var refusal = record.GetProperty("refusal");
        Action union = () => Brep.Boolean(second, first, BrepBooleanOperation.Union, Zone);

        await Assert.That(record.GetProperty("accepted").GetBoolean()).IsFalse();
        await Assert.That(refusal.GetProperty("kind").GetString()).IsEqualTo("StageFailed");
        await Assert.That(refusal.GetProperty("status").GetInt32()).IsEqualTo(1001);
        await Assert.That(refusal.GetProperty("reason").GetString()).Contains("stage: Merge");
        await Assert.That(union).Throws<InvalidOperationException>()
            .WithMessageMatching("*placed a face in the wrong radial sector*");
    }

    private static ProtoEdgeId FindVerticalSection(ProtoBodyFaceIntersections graph) => graph.Edges.Single(id =>
    {
        var edge = graph.Topology.GetEdge(id);
        return edge.Definition?.Sources is { First.IsOnFace: true, Second.IsOnFace: true } &&
            Math.Abs(edge.Curve.Evaluate(edge.Interval.Min).Z -
            edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left).Z) > 3;
    });

    [Test]
    public async Task Should_refuse_the_tilted_union_with_explicit_zero_vertex_and_edge_zones()
    {
        var (first, second, _) = MakeTiltedCubes(withEntityZones: false);
        var expected = (await SolidCoreReference.ReadObservations("coincident_line_preclassification",
            "TEDTOOLKIT_COINCIDENT_LINE_PRECLASSIFICATION_REFERENCE"))["wr619-zero-zones"];
        Action union = () => Brep.Boolean(first, second, BrepBooleanOperation.Union, Zone);

        await Assert.That(expected[2]).IsEqualTo(0);
        await Assert.That(union).Throws<InvalidOperationException>();
    }

    private static (Brep First, Brep Second, Point3d Origin) MakeTiltedCubes(bool withEntityZones = true)
    {
        var angle = Math.Atan(.1);
        var origin = new Point3d(2 - 20 * TiltedCubeGap, 20 - TiltedCubeGap, 0);
        if (!Frame3d.TryCreate(origin, new(Math.Cos(angle), Math.Sin(angle), 0),
                new(-Math.Sin(angle), Math.Cos(angle), 0), out var tilted))
            throw new InvalidOperationException("The tilted box needs a finite orthonormal frame.");
        var left = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-2, 16, 0)), 4, 4, 4);
        var right = BrepPrimitives.CreateBox(tilted, 4, 4, 4);
        return withEntityZones ? (WithZones(left), WithZones(right), origin) : (left, right, origin);

        static Brep WithZones(Brep body) =>
            new(body.Vertices.ToArray().Select(v => v with { Tolerance = Zone }).ToArray(),
                body.Edges.ToArray().Select(e => e with { Tolerance = Zone }).ToArray(),
                body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray(), Zone);
    }

    private static (Brep Source, Brep Target, BrepVertexId Vertex, BrepEdgeId Line) MakeOperands(double distance, double station)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 2, 4, 2);
        var source = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(distance, station, 0)), .5, .5, .5);
        var vertices = source.Vertices.ToArray();
        var vertex = Array.FindIndex(vertices, value => value.Point == new Point3d(distance, station, 0));
        vertices[vertex] = vertices[vertex] with { Tolerance = 1e-5 };
        source = new Brep(vertices, source.Edges.ToArray(), source.Loops.ToArray(), source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray());
        var edges = box.Edges.ToArray();
        var line = Array.FindIndex(edges, edge => OnAxis(box.GetVertex(edge.StartVertex!.Value).Point) &&
            OnAxis(box.GetVertex(edge.EndVertex!.Value).Point));
        edges[line] = edges[line] with { Tolerance = 1e-5 };
        var target = new Brep(box.Vertices.ToArray(), edges, box.Loops.ToArray(), box.Faces.ToArray(),
            box.Shells.ToArray(), box.Regions.ToArray());
        return (source, target, new(vertex), new(line));

        static bool OnAxis(Point3d point) => point.X == 0 && point.Z == 0;
    }
}
