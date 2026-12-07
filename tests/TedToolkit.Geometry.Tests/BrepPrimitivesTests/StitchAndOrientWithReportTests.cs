using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed partial class StitchAndOrientWithReportTests
{
    private const double Gap = 1e-5;

    /// <summary>Preserves exact closures and distinguishes the geometric gap from the applied tolerance increase.</summary>
    [Test]
    [Arguments("offset", Gap)]
    [Arguments("exact", 0d)]
    public async Task Should_report_endpoint_and_line_closures(string sample, double gap)
    {
        var native = await Read(sample);
        Brep[] inputs = [WithZones(Square(0, 0)), WithZones(Square(1 + gap, 0))];
        var result = BrepStitcher.StitchAndOrientWithReport(inputs);

        await Assert.That(result.Body.Edges.Length).IsEqualTo(7);
        await Assert.That(result.Body.Vertices.Length).IsEqualTo(6);
        await Assert.That(result.Closures.Length).IsEqualTo(3);
        await Compare(result.Closures.Where(closure => closure.Change is BrepStitchChange.VertexMerge), native, 0, (1 + gap) - 1);
        await Compare(result.Closures.Where(closure => closure.Change is BrepStitchChange.EdgeMerge), native, 1, (1 + gap) - 1);

        var plain = BrepStitcher.StitchAndOrient(inputs);
        await Assert.That(VertexTolerances(result.Body).SequenceEqual(VertexTolerances(plain))).IsTrue();
        await Assert.That(EdgeTolerances(result.Body).SequenceEqual(EdgeTolerances(plain))).IsTrue();

        var record = BrepConverter.ToRecordWithRadialUses(BrepStitcher.Compose(inputs));
        var portable = BrepOperations.StitchAndOrientWithReport(record);
        await Assert.That(portable.Closures.SequenceEqual(result.Closures)).IsTrue();
        var roundTrip = BrepConverter.ToKernel(portable.Body);
        await Assert.That(VertexTolerances(roundTrip).SequenceEqual(VertexTolerances(result.Body))).IsTrue();
        await Assert.That(EdgeTolerances(roundTrip).SequenceEqual(EdgeTolerances(result.Body))).IsTrue();
    }

    /// <summary>Retains the original curve witnesses for cuts that reuse existing vertices.</summary>
    [Test]
    public async Task Should_report_projected_splits_and_their_combined_vertex_growth()
    {
        var native = await Read("partial");
        Brep[] inputs = [WithZones(Square(0, 0)), WithZones(Square(.5, 1 + Gap))];
        var result = BrepStitcher.StitchAndOrientWithReport(inputs);
        var splits = result.Closures.Where(closure => closure.Change is BrepStitchChange.EdgeSplit).ToArray();
        var expected = native.Where(row => row[0] == 3).ToArray();
        var nativeVertexMerges = native.Where(row => row[0] == 0).ToArray();

        await Assert.That(splits.Length).IsEqualTo(expected.Length);
        await Assert.That(result.Closures.Count(closure => closure.Change is BrepStitchChange.VertexMerge)).IsEqualTo(0);
        await Assert.That(result.Body.Edges.Length).IsEqualTo(9);
        var composed = BrepStitcher.Compose(inputs);
        for (var i = 0; i < splits.Length; i++)
        {
            var closure = splits[i];
            var change = (BrepStitchChange.EdgeSplit)closure.Change;
            var edge = composed.GetEdge(change.Edge);
            var witness = edge.Curve.Evaluate(change.Parameter).OffsetFrom(composed.GetVertex(change.Vertex).Point).Length;
            await Assert.That(witness).IsGreaterThan(0);
            await CheckAccounting(closure, witness);
            await Assert.That(closure.GapUpperBound).IsEqualTo(expected[i][1]).Within(1e-12);
            await Assert.That(closure.ToleranceGrowth).IsEqualTo(nativeVertexMerges[i][4]).Within(1e-12);
        }
        await Compare(result.Closures.Where(closure => closure.Change is BrepStitchChange.EdgeMerge), native, 1, (1 + Gap) - 1);
    }

    /// <summary>Bounds the complete short edge to its surviving vertex while retaining the stored tolerance.</summary>
    [Test]
    public async Task Should_bound_the_removed_trace_of_a_short_edge()
    {
        var native = await Read("squeeze");
        Point3d[] corners = [new(0, Gap, 0), new(Gap, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        var boundary = Enumerable.Range(0, corners.Length)
            .Select(index => (ICurve3d)new LineSegment3d(corners[index], corners[(index + 1) % corners.Length])).ToArray();
        var source = WithZones(BrepPrimitives.CreatePlanarFaces(boundary, 1e-7));
        var result = BrepStitcher.StitchAndOrientWithReport(source);

        await Assert.That(source.Edges.Length).IsEqualTo(5);
        await Assert.That(result.Body.Edges.Length).IsEqualTo(4);
        await Compare(result.Closures, native, 2, corners[0].OffsetFrom(corners[1]).Length);
        var change = (BrepStitchChange.ShortEdgeCollapse)result.Closures.Single().Change;
        var edge = source.GetEdge(change.Edge);
        await Assert.That(edge.StartVertex == change.Kept || edge.EndVertex == change.Kept).IsTrue();
        await Assert.That(edge.StartVertex == change.Removed || edge.EndVertex == change.Removed).IsTrue();
    }

    /// <summary>Records the edge tolerance increase and applies its endpoint tolerance floor.</summary>
    [Test]
    public async Task Should_store_the_tolerance_growth_of_a_curved_boundary()
    {
        var native = await Read("cylinder");
        var result = BrepStitcher.StitchAndOrientWithReport([HalfCylinder(0), HalfCylinder(1 + Gap)]);
        await Compare(result.Closures.Where(closure => closure.Change is BrepStitchChange.VertexMerge), native, 0, (1 + Gap) - 1);
        var joins = result.Closures.Where(closure => closure.Change is BrepStitchChange.EdgeMerge).ToArray();
        await Compare(joins, native, 1, (1 + Gap) - 1);
        var sewn = result.Body.Edges.ToArray().Single(edge => edge.Tolerance > Gap);
        await Assert.That(sewn.Tolerance).IsEqualTo(joins.Single().ToleranceAfter);
        await Assert.That(result.Body.GetVertex(sewn.StartVertex!.Value).Tolerance).IsGreaterThanOrEqualTo(sewn.Tolerance);
        await Assert.That(result.Body.GetVertex(sewn.EndVertex!.Value).Tolerance).IsGreaterThanOrEqualTo(sewn.Tolerance);
    }

    /// <summary>Applies the local zone sum separately to vertex pairs, edge pairs and split projections.</summary>
    [Test]
    [Arguments("vertex", .00055, true)]
    [Arguments("vertex", .00065, false)]
    [Arguments("edge", .00055, true)]
    [Arguments("edge", .00065, false)]
    [Arguments("split", .00055, true)]
    [Arguments("split", .00065, false)]
    public async Task Should_apply_the_summed_local_tolerances(string stage, double distance, bool accepted)
    {
        var key = $"local-{stage}-{(accepted ? "in" : "out")}";
        var reference = await ReadReference();
        var rows = reference[key].Chunk(5).ToArray();
        var inputs = LocalZoneInputs(stage, distance);
        var result = BrepStitcher.StitchAndOrientWithReport(inputs);
        await CheckTopology(result.Body, reference[key + "-topology"]);
        var advanced = BrepStitcher.StitchAdvanced(inputs, 2e-5);
        await CheckTopology(advanced.Body, reference[key + "-topology"]);

        if (stage == "split")
        {
            await Assert.That(result.Closures.Length).IsEqualTo(accepted ? 1 : 0);
            if (accepted)
            {
                var closure = result.Closures.Single();
                await Assert.That(closure.Change is BrepStitchChange.EdgeSplit).IsTrue();
                await CheckAccounting(closure, distance);
                await Assert.That(closure.GapUpperBound).IsEqualTo(rows[0][1]).Within(1e-12);
                await Assert.That(closure.ToleranceAfter).IsEqualTo(rows[1][3]).Within(1e-12);
            }
            return;
        }

        var vertexGap = stage == "vertex" ? (1 + distance) - 1 : 0;
        await Compare(result.Closures.Where(closure => closure.Change is BrepStitchChange.VertexMerge), rows, 0, vertexGap);
        await Compare(result.Closures.Where(closure => closure.Change is BrepStitchChange.EdgeMerge), rows, 1, distance);
        if (stage == "vertex")
        {
            var record = BrepConverter.ToRecordWithRadialUses(BrepStitcher.Gather(inputs));
            var portable = BrepOperations.Stitch(record, 2e-5);
            await CheckTopology(BrepConverter.ToKernel(portable.Body), reference[key + "-topology"]);
        }
    }

    /// <summary>Sews translated conic arcs and a full ellipse into their matching planar boundaries.</summary>
    [Test]
    [Arguments("hyperbola")]
    [Arguments("parabola")]
    [Arguments("ellipse")]
    [Arguments("conic-disc")]
    public async Task Should_match_the_conic_closures_and_face_topology(string kind)
    {
        const double distance = 1e-6;
        var reference = await ReadReference();
        var rows = reference[kind].Chunk(5).ToArray();
        var inputs = ConicInputs(kind, distance);
        var result = BrepStitcher.StitchAndOrientWithReport(inputs);
        await CheckTopology(result.Body, reference[kind + "-topology"]);
        await Compare(result.Closures.Where(closure => closure.Change is BrepStitchChange.VertexMerge), rows, 0, distance - 1e-14);
        await Compare(result.Closures.Where(closure => closure.Change is BrepStitchChange.EdgeMerge), rows, 1, distance - 1e-14);
        if (kind == "conic-disc")
            await Assert.That(result.Body.Faces.ToArray().Count(face => face.Loops.Length == 2)).IsEqualTo(1);
    }

    /// <summary>Leaves the supplied snapshots intact when an accepted seam has no geometric certificate.</summary>
    [Test]
    public async Task Should_leave_the_input_unchanged_when_a_closure_cannot_be_certified()
    {
        var first = WithZones(Square(0, 0));
        var other = WithZones(Square(1 + Gap, 0));
        var edges = other.Edges.ToArray();
        edges[3] = edges[3] with { Curve = new EvaluateOnlyCurve(edges[3].Curve) };
        Brep[] inputs = [first, Copy(other, other.Vertices.ToArray(), edges)];
        var sewn = BrepStitcher.StitchAndOrient(inputs);
        await Assert.That(sewn.Vertices.Length).IsEqualTo(6);
        await Assert.That(sewn.Edges.Length).IsEqualTo(7);

        Action attempt = () => BrepStitcher.StitchAndOrientWithReport(inputs);
        await Assert.That(attempt).Throws<NotSupportedException>();
        foreach (var input in inputs)
        {
            await Assert.That(input.Edges.Length).IsEqualTo(4);
            await Assert.That(input.Vertices.Length).IsEqualTo(4);
            await Assert.That(VertexTolerances(input).All(value => value == Gap)).IsTrue();
            await Assert.That(EdgeTolerances(input).All(value => value == Gap)).IsTrue();
        }

        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();
        Action canceled = () => BrepStitcher.StitchAndOrientWithReport(inputs, cancellationToken: cancellation.Token);
        await Assert.That(canceled).Throws<OperationCanceledException>();
    }

    private static Brep Square(double x, double y) =>
        BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity.Translate(new(x, y, 0)), 1, 1);

    private static Brep HalfCylinder(double z)
    {
        var profile = new LineSegment3d(new(2, 0, z), new(2, 0, z + 1)).ToBSplineCurve();
        var surface = BSplineSurface.CreateRevolutionSector(profile, Frame3d.Identity, new(0, 180));
        return WithZones(BrepPrimitives.CreateSurfaceSheet(surface));
    }

    private static Brep[] LocalZoneInputs(string stage, double gap)
    {
        if (stage == "vertex")
            return [WithZones(Square(0, 0), .0003, .0004), WithZones(Square(1 + gap, 0), .0003, .0004)];

        if (stage == "edge")
        {
            var first = WithZones(Square(0, 0), Gap, .0003);
            var second = WithZones(Square(1, 0), Gap, .0003);
            var edges = second.Edges.ToArray();
            var seam = edges[3];
            edges[3] = seam with
            {
                Curve = new LineSegment3d(seam.Curve.Evaluate(0) with { Z = gap }, seam.Curve.Evaluate(1) with { Z = gap })
            };
            return [first, Copy(second, second.Vertices.ToArray(), edges)];
        }

        var d = gap / Math.Sqrt(2);
        return
        [
            WithZones(BrepPrimitives.CreatePlanarFaces(Polygon([default, new(2, 0, 0), new(0, 2, 0)])), .0004, .0002),
            WithZones(BrepPrimitives.CreatePlanarFaces(Polygon([new(1 + d, 1 + d, 0), new(1.3, 1.4, 0), new(1.4, 1.3, 0)])), .0004, .0002),
        ];
    }

    private static Brep[] ConicInputs(string kind, double distance)
    {
        const double zone = 2e-5;
        var first = CreateConic(kind, 0);
        var second = CreateConic(kind, -distance);
        if (kind == "conic-disc")
        {
            var outer = Polygon([new(-5, -5, 0), new(5, -5, 0), new(5, 5, 0), new(-5, 5, 0)]);
            return
            [
                WithZones(BrepPrimitives.CreatePlanarFaces([first], 1e-7), zone, zone),
                WithZones(BrepPrimitives.CreatePlanarFaces([second, .. outer], 1e-7), zone, zone),
            ];
        }

        var a = first.Evaluate(first.DomainStart);
        var b = first.Evaluate(first.DomainEnd);
        var c = second.Evaluate(second.DomainStart);
        var d = second.Evaluate(second.DomainEnd);
        var e = new Point3d(-10, d.Y, 0);
        var f = new Point3d(-10, c.Y, 0);
        return
        [
            WithZones(BrepPrimitives.CreatePlanarFaces([first, new LineSegment3d(b, a)], 1e-7), zone, zone),
            WithZones(BrepPrimitives.CreatePlanarFaces([second, new LineSegment3d(d, e), new LineSegment3d(e, f),
                new LineSegment3d(f, c)], 1e-7), zone, zone),
        ];
    }

    private static ICurve3d CreateConic(string kind, double x)
    {
        var frame = Frame3d.Identity.Translate(new(x, 0, 0));
        return kind switch
        {
            "hyperbola" => new Hyperbola3d(frame, 2, 1).ToBSplineCurve(),
            "parabola" => new Parabola3d(frame, .5, new(-1, 1)).ToBSplineCurve(),
            "ellipse" => new EllipticalArc3d(new(frame, 2, 1), -Math.PI / 3, 2 * Math.PI / 3),
            "conic-disc" => new Ellipse3d(frame, 2, 1),
            _ => throw new ArgumentOutOfRangeException(nameof(kind)),
        };
    }

    private static ICurve3d[] Polygon(Point3d[] points) => Enumerable.Range(0, points.Length)
        .Select(index => (ICurve3d)new LineSegment3d(points[index], points[(index + 1) % points.Length])).ToArray();

    private static Brep WithZones(Brep body, double vertexZone = Gap, double edgeZone = Gap) => Copy(body,
        Array.ConvertAll(body.Vertices.ToArray(), vertex => vertex with { Tolerance = vertexZone }),
        Array.ConvertAll(body.Edges.ToArray(), edge => edge with { Tolerance = edgeZone }));

    private static Brep Copy(Brep body, BrepVertex[] vertices, BrepEdge[] edges) =>
        new(vertices, edges, body.Loops.ToArray(), body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray(), body.Tolerance);

    private static double[] VertexTolerances(Brep body) => Array.ConvertAll(body.Vertices.ToArray(), vertex => vertex.Tolerance);

    private static double[] EdgeTolerances(Brep body) => Array.ConvertAll(body.Edges.ToArray(), edge => edge.Tolerance);

    private static async Task<double[][]> Read(string sample) => (await ReadReference())[sample].Chunk(5).ToArray();

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() =>
        SolidCoreReference.ReadObservations("stitch_closure_report", "TEDTOOLKIT_STITCH_CLOSURE_REPORT_REFERENCE");

    private static async Task CheckTopology(Brep body, double[] expected)
    {
        await Assert.That(body.Vertices.Length).IsEqualTo((int)expected[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)expected[1]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)expected[2]);
        var lamina = Enumerable.Range(0, body.Edges.Length).Count(index => body.IsLaminaEdge(new(index)));
        await Assert.That(lamina).IsEqualTo((int)expected[3]);
    }

    private static async Task Compare(IEnumerable<BrepStitchClosure> actual, double[][] reference, int kind, double witness)
    {
        var closures = actual.ToArray();
        var expected = reference.Where(row => row[0] == kind).ToArray();
        await Assert.That(closures.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < closures.Length; i++)
        {
            var closure = closures[i];
            await CheckAccounting(closure, witness);
            await Assert.That(closure.GapUpperBound).IsEqualTo(expected[i][1]).Within(1e-12);
            await Assert.That(closure.ToleranceBefore).IsEqualTo(expected[i][2]).Within(1e-12);
            await Assert.That(closure.ToleranceAfter).IsEqualTo(expected[i][3]).Within(1e-12);
            await Assert.That(closure.ToleranceGrowth).IsEqualTo(expected[i][4]).Within(1e-12);
        }
    }

    private static async Task CheckAccounting(BrepStitchClosure closure, double witness)
    {
        await Assert.That(closure.Pass).IsEqualTo(1);
        await Assert.That(closure.GapUpperBound).IsGreaterThanOrEqualTo(Math.Max(0, witness - 1e-17));
        await Assert.That(closure.ToleranceGrowth).IsGreaterThanOrEqualTo(closure.ToleranceAfter - closure.ToleranceBefore);
        if (closure.ToleranceAfter == closure.ToleranceBefore)
            await Assert.That(closure.ToleranceGrowth).IsEqualTo(0);
    }

    private sealed class EvaluateOnlyCurve(ICurve3d curve) : ICurve3d
    {
        public double DomainStart => curve.DomainStart;
        public double DomainEnd => curve.DomainEnd;
        public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) => curve.EvaluateJet(parameter, side);
    }
}
