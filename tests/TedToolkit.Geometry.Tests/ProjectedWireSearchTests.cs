namespace TedToolkit.Geometry.Tests;

internal sealed class ProjectedWireSearchTests
{
    private const double Tolerance = 1e-8;
    private static readonly PlaneProjection3d View = PlaneProjection3d.Parallel(default, new(0, 0, 1));

    [Test]
    [Arguments("line-trim")]
    [Arguments("spline")]
    [Arguments("rational-trim")]
    [Arguments("circle")]
    public async Task Should_match_the_native_edge_witness_on_the_authored_interval(string name)
    {
        var native = await Native();
        var row = native[name];
        var (curve, range, target) = name switch
        {
            "line-trim" => ((ICurve3d)new Line3d(new(0, 2, 1), new(1, 0, 0)), new ParameterInterval(2, 5), new Point3d(0, 0, 10)),
            "rational-trim" => ((ICurve3d)new BSplineCurve(2, [new(0, 1, 0), new(4, 1, .5), new(1, 1, 1)],
                [0, 0, 0, 1, 1, 1], [1, 2, 4]), new(.15, .8), default),
            "circle" => ((ICurve3d)new CircularArc3d(new Circle3d(Frame3d.Identity.Translate(new(0, 0, 2)), 2),
                0, 260 * Math.PI / 180), new(0, 260 * Math.PI / 180), new(.25, 1, 12)),
            _ => ((ICurve3d)Polynomial(), new(0, 1), default),
        };
        var body = Wire(curve, range);
        await Assert.That(body.TryFindFarthestProjectedPointOnEdge(new(0), target, View, Tolerance,
            out var witness, out var bounds)).IsTrue();
        var parameter = witness.EdgeParameter.GetValueOrDefault(double.NaN);
        await Assert.That(witness.Edge).IsEqualTo(new BrepEdgeId(0));
        await Assert.That(range.Contains(parameter)).IsTrue();
        await Assert.That(witness.Point).IsEqualTo(curve.Evaluate(parameter));
        if (name != "circle")
            await Assert.That(parameter).IsEqualTo(row[0]).Within(1e-7);
        await Assert.That(witness.Point.OffsetFrom(new(row[1], row[2], row[3])).Length).IsLessThan(1e-7);
        await AssertCertificate(witness, bounds, target, row[4]);
    }

    [Test]
    [Arguments("line-vertex")]
    [Arguments("wire-wins")]
    [Arguments("isolated-wins")]
    public async Task Should_match_native_topology_selection(string name)
    {
        var native = await Native();
        var row = native[name];
        var target = name == "line-vertex" ? new Point3d(0, 0, 10) : default;
        var body = name switch
        {
            "line-vertex" => Wire(new Line3d(new(0, 2, 1), new(1, 0, 0)), new(2, 5)),
            "isolated-wins" => Wire(Polynomial(), new(0, 1), new(-6, .5, -4)),
            _ => Wire(Polynomial(), new(0, 1)),
        };
        await Assert.That(body.TryFindFarthestProjectedPoint(target, View, Tolerance, out var witness, out var bounds)).IsTrue();
        if (row[0] == 0d)
        {
            var expectedVertex = new BrepVertexId(name == "line-vertex" ? 1 : 2);
            await Assert.That(witness.Vertex).IsEqualTo(expectedVertex);
            await Assert.That(witness.Point).IsEqualTo(body.Vertices[expectedVertex.Index].Point);
        }
        else
        {
            await Assert.That(witness.Edge).IsEqualTo(new BrepEdgeId(0));
            await Assert.That(witness.EdgeParameter.GetValueOrDefault(double.NaN)).IsGreaterThan(0);
            await Assert.That(witness.EdgeParameter.GetValueOrDefault(double.NaN)).IsLessThan(1);
        }
        await AssertCertificate(witness, bounds, target, row[1]);
    }

    [Test]
    public async Task Should_compare_sheet_edges_and_an_isolated_vertex_in_one_search()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 2);
        var isolated = new BrepVertex(new Point3d(3, -4, 8));
        var vertices = sheet.Vertices.ToArray().Append(isolated).ToArray();
        var added = new BrepVertexId(vertices.Length - 1);
        var shells = sheet.Shells.ToArray().Append(new BrepShell(new(0), [], null, added)).ToArray();
        var body = new Brep(vertices, sheet.Edges.ToArray(), sheet.Loops.ToArray(), sheet.Faces.ToArray(), shells,
            [new(true, [new(0), new(1)])]);
        await Assert.That(body.TryFindFarthestProjectedPoint(default, View, Tolerance, out var witness, out var bounds)).IsTrue();
        await Assert.That(witness.Vertex).IsEqualTo(added);
        await Assert.That(witness.Point).IsEqualTo(isolated.Point);
        await AssertCertificate(witness, bounds, default, 5);
    }

    [Test]
    public async Task Should_use_the_interior_side_at_a_discontinuous_trim_endpoint()
    {
        var jump = BSplineCurve.FromControlNet(1, [default, new(1, 0, 0), new(10, 0, 0), new(11, 0, 0)],
            [0, 0, .5, .5, 1, 1]);
        var body = Wire(jump, new(0, .5));
        await Assert.That(body.TryFindFarthestProjectedPointOnEdge(new(0), default, View, Tolerance,
            out var witness, out var bounds)).IsTrue();
        await Assert.That(witness.EdgeParameter).IsEqualTo(.5);
        await Assert.That(witness.Point).IsEqualTo(new Point3d(1, 0, 0));
        await AssertCertificate(witness, bounds, default, 1);
    }

    /// <summary>Certifies zero distance on a wire and the maximum on a trimmed affine sheet.</summary>
    [Test]
    public async Task Should_handle_zero_distance_and_certify_a_trimmed_body()
    {
        var line = Wire(new Line3d(new(2, 3, 1), new(0, 0, 1)), new(2, 5));
        var target = new Point3d(2, 3, 9);
        await Assert.That(line.TryFindFarthestProjectedPointOnEdge(new(0), target, View, Tolerance,
            out var point, out var bounds)).IsTrue();
        await AssertCertificate(point, bounds, target, 0);
        var disk = BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 2);
        var diskTarget = new Point3d(0, 1, 10);
        await Assert.That(disk.TryFindFarthestProjectedPoint(diskTarget, View, Tolerance, out var diskPoint, out var diskBounds)).IsTrue();
        await Assert.That(diskPoint.Point.OffsetFrom(new(0, -2, 0)).Length).IsLessThan(1e-7);
        await AssertCertificate(diskPoint, diskBounds, diskTarget, 3);
        await Assert.That(() => line.TryFindFarthestProjectedPoint(default, View, Tolerance, out _, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task AssertCertificate(BrepProjectedPoint witness, ParameterInterval bounds, Point3d target, double expected)
    {
        var measured = double.Hypot(witness.Point.X - target.X, witness.Point.Y - target.Y);
        await Assert.That(measured).IsEqualTo(expected).Within(Tolerance);
        await Assert.That(bounds.Min).IsLessThanOrEqualTo(expected + 1e-12);
        await Assert.That(bounds.Min).IsLessThanOrEqualTo(measured);
        await Assert.That(bounds.Max).IsGreaterThanOrEqualTo(expected - 1e-12);
        await Assert.That(bounds.Length).IsLessThanOrEqualTo(Tolerance);
    }

    private static BSplineCurve Polynomial() =>
        new(2, [new(.5, 1, 0), new(4, 1, .5), new(1, 1, 1)], [0, 0, 0, 1, 1, 1]);

    private static Brep Wire(ICurve3d curve, ParameterInterval range, Point3d? isolated = null)
    {
        var vertices = new List<BrepVertex>
        {
            new(curve.Evaluate(range.Min)),
            new(curve.Evaluate(range.Max, SplineKnotSide.Left)),
        };
        var shells = new List<BrepShell> { new(new(0), [], [new(0)]) };
        if (isolated is Point3d point)
        {
            shells.Add(new(new(0), [], null, new BrepVertexId(vertices.Count)));
            vertices.Add(new(point));
        }
        return new(vertices.ToArray(), [new(curve, range, new BrepVertexId(0), new BrepVertexId(1))], [], [],
            shells.ToArray(), [new(true, Enumerable.Range(0, shells.Count).Select(index => new BrepShellId(index)).ToArray())]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("projected_wire_search", "TEDTOOLKIT_PROJECTED_WIRE_SEARCH_REFERENCE");
}
