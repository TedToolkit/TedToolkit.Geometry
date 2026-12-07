using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class FaceMergeTests
{
    private const double Tolerance = 1e-5;

    [Test]
    [Arguments("removed", 0)]
    [Arguments("kept", 4)]
    [Arguments("single-kept", 1)]
    public async Task Should_merge_an_imprinted_cube_and_keep_selected_record_edges(string key, int retained)
    {
        var native = await ReadNative();
        var body = ImprintBox();
        await Verify(native["imprinted"], body);
        var seams = ReadEdgesInPlane(body, axis: 0, value: 1);
        await Assert.That(seams.Length).IsEqualTo(4);
        var keep = retained switch
        {
            4 => seams,
            1 => seams.Intersect(ReadEdgesInPlane(body, axis: 2, value: 0)).ToArray(),
            _ => [],
        };

        var record = BrepConverter.ToRecordWithRadialUses(body);
        var result = BrepConverter.ToKernel(BrepOperations.MergeFaces(record, keep));
        await Verify(native[key], result);
        await Assert.That(result.GetSurfaceArea()).IsEqualTo(24).Within(1e-8);
        await Assert.That(ReadEdgesInPlane(result, axis: 0, value: 1).Length).IsEqualTo(retained);
        await Assert.That(body.Faces.Length).IsEqualTo(10);
    }

    [Test]
    [Arguments("removed", 0)]
    [Arguments("single-kept", 1)]
    [Arguments("kept", 4)]
    public async Task Should_carry_the_source_coverage_of_each_face_and_edge_through_compaction(string key, int retained)
    {
        var native = await SolidCoreReference.ReadObservations("brep_provenance", "TEDTOOLKIT_BREP_PROVENANCE_REFERENCE");
        var body = ImprintBox();
        var seams = ReadEdgesInPlane(body, axis: 0, value: 1);
        var keep = retained switch
        {
            4 => seams,
            1 => seams.Intersect(ReadEdgesInPlane(body, axis: 2, value: 0)).ToArray(),
            _ => [],
        };

        var input = new BrepProvenance(body);
        var orderedFaces = Enumerable.Range(0, body.Faces.Length).OrderBy(i => ReadKey(FaceBounds(body, i))).ToArray();
        var orderedEdges = Enumerable.Range(0, body.Edges.Length).OrderBy(i => ReadKey(EdgeBounds(body, i))).ToArray();
        for (var rank = 0; rank < orderedFaces.Length; rank++)
            input = input.WithFace(new(orderedFaces[rank]), new Coverage(1 << rank));
        for (var rank = 0; rank < orderedEdges.Length; rank++)
            input = input.WithEdge(new(orderedEdges[rank]), new Coverage(1 << rank));

        var result = input.RemoveRedundantTopology(keep);
        var faces = Enumerable.Range(0, result.Body.Faces.Length).Select(i =>
            (Bounds: ReadKey(FaceBounds(result.Body, i)), Value: result.GetFace<Coverage>(new(i))?.Value ?? 0));
        var edges = Enumerable.Range(0, result.Body.Edges.Length).Select(i =>
            (Bounds: ReadKey(EdgeBounds(result.Body, i)), Value: result.GetEdge<Coverage>(new(i))?.Value ?? 0));
        foreach (var (entity, rows) in new[] { ("faces", faces), ("edges", edges) })
        {
            var observed = rows.OrderBy(row => row.Bounds).ThenBy(row => row.Value).SelectMany(row =>
            {
                var (x0, y0, z0, x1, y1, z1) = row.Bounds;
                return new double[] { x0, y0, z0, x1, y1, z1, row.Value };
            }).ToArray();
            var expected = native[$"cleanup-{key}-{entity}"];
            await Assert.That(observed.SequenceEqual(expected)).IsTrue()
                .Because($"{entity} expected [{string.Join(", ", expected)}], observed [{string.Join(", ", observed)}]");
        }

        await Assert.That(result.Body.IsManifoldSolid).IsTrue();
        await Assert.That(result.Body.GetVolume()).IsEqualTo(8).Within(1e-8);
        await Assert.That(input.Body.Faces.Length).IsEqualTo(10);
        foreach (var seam in seams)
            await Assert.That(input.GetEdge<Coverage>(seam)!.Value).IsEqualTo(1 << Array.IndexOf(orderedEdges, seam.Index));
        await Assert.That(() => input.RemoveRedundantTopology([new(99)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => input.RemoveRedundantTopology(cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_merge_adjacent_planar_faces_without_connecting_disjoint_material()
    {
        var native = await ReadNative();
        var a = Box(default, 1, 1, 1);
        var b = Box(new(1, 0, 0), 1, 1, 1);
        var joined = Brep.Boolean(a, b, BrepBooleanOperation.Union);
        await Verify(native["union"], Merge(joined));

        var separate = Box(new(4, 0, 0), 1, 1, 1);
        var compound = BrepStitcher.Gather([ImprintBox(), separate]);
        var result = Merge(compound);
        await Verify(native["disjoint"], result);
        await Assert.That(result.GetMaterialCensus().SolidCount).IsEqualTo(2);
    }

    [Test]
    [Arguments("cylinder-merged", false)]
    [Arguments("cylinder-kept", true)]
    public async Task Should_merge_axial_periodic_bands_and_preserve_the_required_seam(string key, bool keepRim)
    {
        var native = await ReadNative();
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 2, 2);
        var imprinted = Imprint(cylinder, Box(new(-3, -3, 1), 6, 6, 2));
        await Verify(native["cylinder-imprinted"], imprinted);
        var rim = ReadEdgesInPlane(imprinted, axis: 2, value: 1);
        await Assert.That(rim.Length).IsEqualTo(1);
        var result = Merge(imprinted, keepRim ? rim : []);
        await Verify(native[key], result);
        var seams = Enumerable.Range(0, result.Edges.Length).Select(i => result.GetRadialEdgeUses(new(i)).ToArray())
            .Count(uses => uses.Length == 2 && uses[0].Face == uses[1].Face);
        await Assert.That(seams).IsEqualTo(keepRim ? 2 : 1);
        await Assert.That(result.GetSurfaceArea(1e-8)).IsEqualTo(16 * Math.PI).Within(1e-7);
    }

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_rejoin_a_shared_spline_chart_without_losing_its_inner_loop(int chart)
    {
        var bowl = TrimmedFaceSilhouetteTests.HoledBowl();
        var plane = new PlanarSurface3d(new(.25, 0, 0), new(0, 1, 0), new(0, 0, 1));
        var cutter = BrepPrimitives.CreatePlanarRectangle(plane, new(0, -.1, 1, 2));
        var graph = new ProtoTopologyManager(.01, Tolerance);
        var discovery = graph.IntersectFacePair((bowl, new(0)), (cutter, new(0)), Tolerance);
        var split = graph.ImprintFaceSections(bowl, discovery.Edges.Span).Body;
        await Assert.That(split.Faces.Length).IsEqualTo(2);
        if (chart != 0)
            split = RetimeSecondFace(split);
        if (chart == 2)
            split = BrepStitcher.FlipFaces(split, [new(1)]);
        var merged = Merge(split);
        await Assert.That(merged.Faces.Length).IsEqualTo(1);
        await Assert.That(merged.Faces[0].Loops.Length).IsEqualTo(2);
        await Assert.That(merged.ClassifyFaceUv(new(0), new(.5, .5)).Location).IsEqualTo(BrepFacePointLocation.Outside);
        await Assert.That(merged.ClassifyFaceUv(new(0), new(.3, .5)).Location).IsEqualTo(BrepFacePointLocation.Interior);
        await Assert.That(merged.GetFaceArea(new(0))).IsEqualTo(bowl.GetFaceArea(new(0))).Within(1e-6);
    }

    private static Brep RetimeSecondFace(Brep source)
    {
        var faces = source.Faces.ToArray();
        var face = faces[1];
        var loops = source.Loops.ToArray();
        var active = face.NurbsForm.ActiveSurfaceBounds;
        var modeled = face.Surface.ActiveSurfaceBounds;
        foreach (var id in face.Loops)
        {
            var loop = loops[id.Index];
            var trims = new BrepTrim[loop.TrimCount];
            for (var i = 0; i < trims.Length; i++)
            {
                var trim = loop.GetTrim(i);
                var curve = trim.ParameterCurve;
                var spline = BrepCurveGeometry.ToBoundedSpline(curve, new(curve.DomainStart, curve.DomainEnd), 0);
                var points = spline.ControlPoints.ToArray();
                for (var j = 0; j < points.Length; j++)
                {
                    var mapped = Map(new(points[j].X, points[j].Y));
                    points[j] = new(mapped.X, mapped.Y, 0);
                }
                trims[i] = trim with { ParameterCurve = BSplineCurve.FromControlNet(spline.Degree, points, spline.Knots, spline.Weights) };
            }
            loops[id.Index] = new(trims, loop.Vertex);
        }
        faces[1] = new(face.NurbsForm.Reparameterize(new(Map(active.Min), Map(active.Max))), face.Loops.ToArray(),
            face.FirstSideIsReversed, face.MassAttribute, new(Map(modeled.Min), Map(modeled.Max)), face.SurfaceLabel);
        return new(source.Vertices.ToArray(), source.Edges.ToArray(), loops, faces, source.Shells.ToArray(), source.Regions.ToArray());

        static Point2d Map(Point2d uv) => new(10 + 3 * uv.X, -5 + 7 * uv.Y);
    }

    [Test]
    public async Task Should_keep_explicit_vertices_and_refuse_an_out_of_range_edge_index()
    {
        var native = await ReadNative();
        var plain = Box(default, 2, 2, 2);
        await Verify(native["plain"], Merge(plain));
        var record = BrepConverter.ToRecord(plain);
        await Assert.That(native["invalid"].Single()).IsEqualTo(1);
        await Assert.That(() => BrepOperations.MergeFaces(record, [new(99)])).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.MergeFaces(record, cancellationToken: new(true))).Throws<OperationCanceledException>();
        var imprinted = ImprintBox();
        var vertex = Enumerable.Range(0, imprinted.Vertices.Length).Select(i => new BrepVertexId(i))
            .First(id => Math.Abs(imprinted.GetVertex(id).Point.X - 1) < 1e-12);
        var point = imprinted.GetVertex(vertex).Point;
        var result = imprinted.RemoveRedundantTopology(keepVertices: [vertex]);
        await Assert.That(result.Faces.Length).IsEqualTo(6);
        await Assert.That(result.Vertices.ToArray().Any(candidate => candidate.Point == point)).IsTrue();
        await Assert.That(result.IsManifoldSolid).IsTrue();
    }

    private static Brep Box(Point3d origin, double x, double y, double z) =>
        BrepPrimitives.CreateBox(Frame3d.Identity.Translate(origin.OffsetFrom(default)), x, y, z);

    private static Brep ImprintBox() => Imprint(Box(default, 2, 2, 2), Box(new(1, -1, -1), 4, 4, 4));

    private static Bounds3d FaceBounds(Brep body, int index) => body.GetFaceBounds(new(index), modelTolerance: 0);

    private static Bounds3d EdgeBounds(Brep body, int index)
    {
        var edge = body.GetEdge(new(index));
        return new(body.GetVertex(edge.StartVertex!.Value).Point, body.GetVertex(edge.EndVertex!.Value).Point);
    }

    private static (int X0, int Y0, int Z0, int X1, int Y1, int Z1) ReadKey(Bounds3d bounds) =>
        ((int)Math.Round(bounds.Min.X), (int)Math.Round(bounds.Min.Y), (int)Math.Round(bounds.Min.Z),
            (int)Math.Round(bounds.Max.X), (int)Math.Round(bounds.Max.Y), (int)Math.Round(bounds.Max.Z));

    private sealed record Coverage(int Value) : IBrepProvenance<Coverage>
    {
        public static ulong Id => BrepProvenance.FirstApplicationId + 54;
        public Coverage Split(Coverage? child) => this;
        public Coverage Merge(Coverage? survivor) => new(Value | (survivor?.Value ?? 0));
        public Coverage Coincident(Coverage? survivor) => Merge(survivor);
    }

    private static Brep Imprint(Brep body, Brep tool)
    {
        var graph = ProtoTopologyManager.IntersectBodyFaces(body, tool, Tolerance);
        return graph.Topology.ImprintFaceSections(graph.First, graph.Edges.AsSpan()).Body;
    }

    private static Brep Merge(Brep source, ReadOnlySpan<BrepEdgeId> retain = default) =>
        BrepConverter.ToKernel(BrepOperations.MergeFaces(BrepConverter.ToRecordWithRadialUses(source), retain));

    private static BrepEdgeId[] ReadEdgesInPlane(Brep body, int axis, double value) =>
        Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).Where(id =>
        {
            var edge = body.GetEdge(id);
            return edge.StartVertex is { } a && edge.EndVertex is { } b &&
                OnPlane(body, a, axis, value) && OnPlane(body, b, axis, value);
        }).ToArray();

    private static bool OnPlane(Brep body, BrepVertexId id, int axis, double value)
    {
        var p = body.GetVertex(id).Point;
        return Math.Abs((axis == 0 ? p.X : p.Z) - value) < 1e-9;
    }

    private static async Task Verify(double[] native, Brep body)
    {
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[3]).Within(1e-7);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckTopology()).IsEmpty();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("face_merge", "TEDTOOLKIT_FACE_MERGE_REFERENCE");
}
