namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceNormalTests
{
    private static readonly BrepFaceId Face = new(0);
    private static readonly BrepEdgeUseReference Bottom = new(Face, 0, 0, false);
    private static readonly BrepFaceUse Up = new(Face, false);

    [Test]
    [Arguments("uv-same", false)]
    [Arguments("uv-opposite", true)]
    public async Task Should_certify_the_normal_in_the_selected_face_sense(string name, bool reversed)
    {
        var row = (await Native())[name];
        var body = CreateRectangle();
        var point = new Point2d(row[1], row[2]);
        await Assert.That(body.TryGetFaceNormalAtUv(new(Face, reversed), point, out var normal)).IsTrue();
        await AssertNormal(normal, row);
    }

    [Test]
    [Arguments("on-face", 1.25, 1.25, 3)]
    [Arguments("near-face", 1.25, 1.25, 3.00000025)]
    [Arguments("on-edge", 1.25, 0, 3)]
    [Arguments("off-face", 1.25, 1.25, 3.001)]
    [Arguments("off-trim", 4.5, 1.25, 3)]
    public async Task Should_require_spatial_and_trim_membership(string name, double x, double y, double z)
    {
        var row = (await Native())[name];
        var body = CreateRectangle();
        var point = new Point3d(x, y, z);
        var matched = body.TryGetFaceParametersAtPoint(Face, point, 1e-6, out var uv);
        await Assert.That(matched).IsEqualTo(row[0] == 1);
        await Assert.That(body.TryGetFaceNormalAtPoint(Up, point, 1e-6, out var normal)).IsEqualTo(matched);
        if (matched)
        {
            await AssertUv(uv, row);
            await AssertNormal(normal, row);
        }
    }

    [Test]
    [Arguments("edge-quarter", .25, false)]
    [Arguments("edge-reversed", .25, true)]
    [Arguments("edge-clamped", -1, false)]
    [Arguments("edge-midpoint", .5, false)]
    public async Task Should_certify_the_normal_at_the_original_edge_parameter(string name, double parameter, bool reverse)
    {
        var row = (await Native())[name];
        var body = CreateRectangle();
        var found = name == "edge-midpoint"
            ? body.TryGetFaceNormalAtEdge(Up, new(0), out var frame)
            : body.TryGetEdgeUseFaceFrame(Bottom, parameter, new(Face, reverse), out frame);
        await Assert.That(found).IsTrue();
        await AssertUv(frame.SurfaceParameters, row);
        await AssertNormal(frame.Normal, row);
    }

    [Test]
    public async Task Should_validate_tolerance_and_the_owned_edge_use()
    {
        var native = await Native();
        await Assert.That(native["zero-tolerance"][0]).IsEqualTo(-1);
        var body = CreateRectangle();
        await Assert.That(() => body.TryGetFaceParametersAtPoint(Face, new(1.25, 1.25, 3), 0, out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.TryGetEdgeUseFaceFrame(Bottom, .25, new(new(1), false), out _))
            .Throws<ArgumentException>();
        await Assert.That(() => body.TryGetEdgeUseFaceFrame(Bottom with { TrimIndex = 4 }, .25, Up, out _))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_map_different_parameter_units_and_recover_a_tolerant_edge_gap()
    {
        var row = (await Native())["edge-quarter"];
        var rectangle = CreateRectangle();
        var trims = rectangle.Loops[0].Edges.ToArray();
        var segment = (LineSegment3d)trims[0].ParameterCurve;
        trims[0] = trims[0] with { ParameterCurve = segment.ToBSplineCurve().Reparameterize(new(2, 6)) };
        var body = WithEdgesAndTrims(rectangle, rectangle.Edges.ToArray(), trims);
        await Assert.That(body.TryGetEdgeUseFaceFrame(Bottom, .25, Up, out var mapped)).IsTrue();
        await AssertUv(mapped.SurfaceParameters, row);

        var edges = rectangle.Edges.ToArray();
        edges[0] = edges[0] with { Tolerance = 1e-5 };
        trims[0] = trims[0] with
        {
            ParameterCurve = new BSplineCurve(2, [segment.Start, new(-.5, -2, 0), segment.End], [2, 2, 2, 6, 6, 6]),
        };
        var tolerant = WithEdgesAndTrims(rectangle, edges, trims);
        await Assert.That(tolerant.TryGetEdgeUseFaceFrame(Bottom, .25, Up, out var corrected)).IsTrue();
        await AssertUv(corrected.SurfaceParameters, row);
        await AssertNormal(corrected.Normal, row);
    }

    [Test]
    public async Task Should_keep_the_two_uv_lifts_of_a_cylindrical_seam()
    {
        var body = BrepPrimitives.CreateCylindricalBox(Frame3d.Identity, 4, 1.5, 3.5, 0, 360);
        var id = Enumerable.Range(0, body.Edges.Length).Select(i => new BrepEdgeId(i)).First(i => IsSeam(body, i));
        var uses = body.GetRadialEdgeUses(id).ToArray();
        var param = body.GetEdge(id).Interval.Midpoint;
        var side = new BrepFaceUse(uses[0].Face, false);
        await Assert.That(body.TryGetEdgeUseFaceFrame(uses[0], param, side, out var first)).IsTrue();
        await Assert.That(body.TryGetEdgeUseFaceFrame(uses[1], param, side, out var second)).IsTrue();
        await Assert.That(first.SurfaceParameters.DistanceTo(second.SurfaceParameters)).IsGreaterThan(.5);
        var face = body.GetFace(side.Face).Surface;
        var a = face.Evaluate(first.SurfaceParameters.X, first.SurfaceParameters.Y);
        var b = face.Evaluate(second.SurfaceParameters.X, second.SurfaceParameters.Y);
        await Assert.That(a.OffsetFrom(b).Length).IsLessThan(1e-12);
        await Assert.That(first.Normal.Direction.Subtract(second.Normal.Direction).Length).IsLessThan(1e-12);

        static bool IsSeam(Brep b, BrepEdgeId edge) =>
            b.GetRadialEdgeUses(edge) is [var a, var c] && a.Face == c.Face;
    }

    private static Brep CreateRectangle() =>
        BrepPrimitives.CreatePlanarRectangle(new PlanarSurface3d(new(1, 2, 3), new(1, 0, 0), new(0, 1, 0)), new(-1, -2, 3, 1));

    private static Brep WithEdgesAndTrims(Brep body, BrepEdge[] edges, BrepEdgeUse[] trims) =>
        new(body.Vertices.ToArray(), edges, [new(trims)], body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray());

    private static async Task AssertUv(Point2d point, double[] row)
    {
        await Assert.That(point.X).IsEqualTo(row[1]).Within(1e-10);
        await Assert.That(point.Y).IsEqualTo(row[2]).Within(1e-10);
    }

    private static async Task AssertNormal(CertifiedSurfaceNormal normal, double[] row)
    {
        var reference = new Vector3d(row[3], row[4], row[5]);
        await Assert.That(normal.Direction.Subtract(reference).Length).IsLessThanOrEqualTo(normal.ErrorBound + row[6]);
        await Assert.That(normal.ErrorBound).IsLessThan(1e-12);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("brep_face_normals", "TEDTOOLKIT_BREP_FACE_NORMALS_REFERENCE");
}
