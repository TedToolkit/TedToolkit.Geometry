namespace TedToolkit.Geometry.Tests;

internal sealed class BrepEdgeUseBinormalTests
{
    private static readonly BrepFaceId Face = new(0);
    private static readonly BrepEdgeUseReference Bottom = new(Face, 0, 0, false);

    [Test]
    [Arguments("forward", 1, .25, false, false)]
    [Arguments("reversed", 1, .25, true, false)]
    [Arguments("clamped", 1, -1d, false, false)]
    [Arguments("missing-project", 1, .25, false, true)]
    [Arguments("missing-recover", 1, .25, false, false)]
    [Arguments("stationary-quadratic", 2, 0d, false, false)]
    [Arguments("stationary-cubic", 3, 0d, false, false)]
    public async Task Should_match_the_native_planar_boundary_directions(string fixture, int degree, double parameter, bool reversed, bool project)
    {
        var body = Rectangle(degree, fixture.StartsWith("missing", StringComparison.Ordinal));
        var reference = (await CurvatureSampleReference.Read())[$"edge-use-binormal-{fixture}"];

        var found = body.TryGetEdgeUseBinormal(Bottom, parameter, new(Face, reversed), out var result,
            includeParameterDirection: true, projectWhenTrimMissing: project);

        await Assert.That(found).IsTrue();
        await Assert.That(result.Point.OffsetFrom(new(reference[0], reference[1], reference[2])).Length).IsLessThan(1e-10);
        var expectedTangent = Direction(reference, 3);
        await Assert.That(result.Tangent.Subtract(expectedTangent).Length).IsLessThan(1e-9 * expectedTangent.Length);
        await Assert.That(result.FaceNormal.Subtract(Direction(reference, 6)).Length).IsLessThan(1e-10);
        await Assert.That(result.Binormal.Subtract(Direction(reference, 9)).Length).IsLessThan(1e-10);
        await Assert.That(result.SurfaceParameters.DistanceTo(new(reference[12], reference[13]))).IsLessThan(1e-10);
        var parameterDirection = result.ParameterDirection!.Value;
        await Assert.That(parameterDirection.X).IsEqualTo(reference[14]).Within(1e-10);
        await Assert.That(parameterDirection.Y).IsEqualTo(reference[15]).Within(1e-10);
        await Assert.That(result.Binormal.Y).IsEqualTo(1).Within(1e-10);
        if (fixture.StartsWith("missing", StringComparison.Ordinal))
            await Assert.That(body.GetLoop(new(0)).Edges[0].ParameterCurve).IsNull();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_preserve_the_two_spherical_seam_occurrences_including_a_pole(bool pole)
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var seam = new BrepEdgeId(0);
        var use = new BrepFaceUse(Face, false);
        var edge = sphere.GetEdge(seam);
        var parameter = pole ? edge.Interval.Min : edge.Interval.Midpoint;
        var reference = await CurvatureSampleReference.Read();
        var results = new List<BrepEdgeUseBinormal>();
        foreach (var occurrence in sphere.GetRadialEdgeUses(seam).ToArray())
        {
            await Assert.That(sphere.TryGetEdgeUseBinormal(occurrence, parameter, use, out var found)).IsTrue();
            results.Add(found);
            if (pole)
                await Assert.That(sphere.TryGetEdgeUseBinormal(occurrence, parameter, use, out _, includeParameterDirection: true)).IsFalse();
        }
        var ordered = results.OrderBy(result => result.SurfaceParameters.X).ToArray();
        await Assert.That(ordered.Length).IsEqualTo(2);
        var bounds = sphere.GetFace(Face).Surface.ActiveSurfaceBounds;
        await Assert.That(ordered[0].SurfaceParameters.X).IsEqualTo(bounds.Min.X).Within(1e-12);
        await Assert.That(ordered[1].SurfaceParameters.X).IsEqualTo(bounds.Max.X).Within(1e-12);
        for (var i = 0; i < ordered.Length; i++)
        {
            var actual = ordered[i];
            var row = reference[$"edge-use-binormal-sphere-{(pole ? "pole" : "seam")}-{i}"];
            await Assert.That(actual.Point.OffsetFrom(new(row[0], row[1], row[2])).Length).IsLessThan(1e-8);
            await Assert.That(actual.Binormal.Subtract(Direction(row, 9)).Length).IsLessThan(1e-8);
            await Assert.That(actual.FaceNormal.Subtract(Direction(row, 6)).Length).IsLessThan(1e-8);
            await Assert.That(actual.Tangent.TryGetLengthAndDirection(out _, out var unit)).IsTrue();
            await Assert.That(Direction(row, 3).TryGetLengthAndDirection(out _, out var native)).IsTrue();
            await Assert.That(unit.Subtract(native).Length).IsLessThan(1e-8);
            await Assert.That(actual.ParameterDirection.HasValue).IsFalse();
        }
    }

    [Test]
    public async Task Should_keep_the_original_parameter_with_a_retimed_trim_and_reject_a_stationary_edge()
    {
        var body = Rectangle(1, false);
        var trims = body.GetLoop(new(0)).Edges.ToArray();
        var source = (BSplineCurve)trims[0].ParameterCurve;
        trims[0] = trims[0] with { ParameterCurve = source.Reparameterize(new(2, 6)) };
        var retimed = WithEdgesAndTrims(body, body.Edges.ToArray(), trims);
        await Assert.That(retimed.TryGetEdgeUseBinormal(Bottom, .25, new(Face, false), out var result)).IsTrue();
        await Assert.That(result.SurfaceParameters).IsEqualTo(new Point2d(1, 0));
        var edges = body.Edges.ToArray();
        edges[0] = edges[0] with { Curve = new BSplineCurve(1, [default, default], [0, 0, 1, 1]) };
        var stationary = WithEdgesAndTrims(body, edges, trims);
        await Assert.That(stationary.TryGetEdgeUseBinormal(Bottom, .5, new(Face, false), out _)).IsFalse();
    }

    [Test]
    public async Task Should_step_off_a_fold_when_the_initial_normal_is_parallel_to_the_tangent()
    {
        var surface = new BSplineSurface(1, 1, [default, new(0, 1, 0), new(1, 0, 0), new(1, 1, 0), new(1, 0, 1), new(1, 1, 1)],
            [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        Point2d[] corners = [new(.5, 0), new(1, 0), new(1, 1), new(.5, 1)];
        var vertices = Array.ConvertAll(corners, p => new BrepVertex(surface.Evaluate(p.X, p.Y)));
        var edges = new BrepEdge[4];
        var trims = new BrepEdgeUse[4];
        for (var i = 0; i < corners.Length; i++)
        {
            var next = (i + 1) % corners.Length;
            edges[i] = new(new LineSegment3d(vertices[i].Point, vertices[next].Point), new(0, 1), new(i), new(next));
            trims[i] = new(new(i), false, new BSplineCurve2d(1, [corners[i], corners[next]], [0, 0, 1, 1]));
        }
        var body = new Brep(vertices, edges, [new(trims)], [new(surface, [new(0)])],
            [new(new(0), [new(Face, false), new(Face, true)])], [new(true, [new(0)])]);
        var native = await CurvatureSampleReference.Read();
        var reference = native["edge-use-binormal-folded-step"];

        var found = body.TryGetEdgeUseBinormal(Bottom, 0, new(Face, false), out var frame);

        await Assert.That(found).IsTrue();
        await Assert.That(body.TryGetFaceNormalAtUv(new(Face, false), new(.5, 0), out var initial)).IsTrue();
        await Assert.That(initial.Direction).IsEqualTo(new Vector3d(0, 0, 1));
        await Assert.That(frame.FaceNormal.Subtract(Direction(reference, 6)).Length).IsLessThan(1e-10);
        await Assert.That(frame.Binormal.Subtract(Direction(reference, 9)).Length).IsLessThan(1e-10);
        await Assert.That(frame.SurfaceParameters).IsEqualTo(new Point2d(.5, 0));
        var expectedDirection = native["surface-parameter-direction-fold"];
        double[] parameters = [.49, .5, .51];
        for (var i = 0; i < parameters.Length; i++)
        {
            await Assert.That(surface.TryGetParameterDirection(new(parameters[i], .35), new(1, 0, 0), out var direction)).IsTrue();
            await Assert.That(direction.X).IsEqualTo(expectedDirection[2 * i]).Within(1e-12);
            await Assert.That(direction.Y).IsEqualTo(expectedDirection[2 * i + 1]).Within(1e-12);
        }
    }

    [Test]
    public async Task Should_repair_the_uv_witness_of_a_tolerant_edge()
    {
        var body = Rectangle(1, false);
        var edges = body.Edges.ToArray();
        edges[0] = edges[0] with { Tolerance = 1e-5 };
        var trims = body.GetLoop(new(0)).Edges.ToArray();
        trims[0] = trims[0] with { ParameterCurve = new LineSegment3d(default, new(3, 0, 0)) };
        var tolerant = WithEdgesAndTrims(body, edges, trims);

        var found = tolerant.TryGetEdgeUseBinormal(Bottom, .25, new(Face, false), out var frame);

        await Assert.That(found).IsTrue();
        await Assert.That(frame.SurfaceParameters.DistanceTo(new(1, 0))).IsLessThan(1e-10);
        await Assert.That(frame.Binormal).IsEqualTo(new Vector3d(0, 1, 0));
    }

    [Test]
    public async Task Should_retry_a_missing_trim_projection_with_the_wider_edge_tolerance()
    {
        var body = Rectangle(1, true);
        var edges = body.Edges.ToArray();
        edges[0] = edges[0] with { Curve = new LineSegment3d(new(0, 0, .0002), new(4, 0, .0002)), Tolerance = 1e-6 };
        var updated = WithEdgesAndTrims(body, edges, body.GetLoop(new(0)).Edges.ToArray());

        var found = updated.TryGetEdgeUseBinormal(Bottom, .25, new(Face, false), out var frame, projectWhenTrimMissing: true);

        await Assert.That(found).IsTrue();
        await Assert.That(frame.Point.Z).IsEqualTo(.0002);
        await Assert.That(frame.SurfaceParameters).IsEqualTo(new Point2d(1, 0));
    }

    private static Brep Rectangle(int degree, bool withoutTrim)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var body = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 4, 3));
        var controls = new Point3d[degree + 1];
        controls[^1] = new(4, 0, 0);
        var curve = new BSplineCurve(degree, controls, [.. new double[degree + 1], .. Enumerable.Repeat(1d, degree + 1)]);
        var edges = body.Edges.ToArray();
        edges[0] = edges[0] with { Curve = curve };
        var trims = body.GetLoop(new(0)).Edges.ToArray();
        trims[0] = trims[0] with { ParameterCurve = withoutTrim ? null! : curve };
        return WithEdgesAndTrims(body, edges, trims);
    }

    private static Brep WithEdgesAndTrims(Brep body, BrepEdge[] edges, BrepEdgeUse[] trims) =>
        new(body.Vertices.ToArray(), edges, [new(trims)], body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray());

    private static Vector3d Direction(double[] row, int start) => new(row[start], row[start + 1], row[start + 2]);
}

internal sealed class SurfaceParameterDirectionTests
{
    [Test]
    [Arguments("skew", 3, 1, 2, 3, 4, 5)]
    [Arguments("zero", 3, 1, 2, 0, 0, 0)]
    [Arguments("dependent", 1, 2, 0, 0, 1, 0)]
    public async Task Should_match_native_projection_into_the_original_tangent_units(string fixture, double u, double vx, double vy,
        double x, double y, double z)
    {
        var surface = new BSplineSurface(1, 1, [default, new(vx, vy, 0), new(u, 0, 0), new(u + vx, vy, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var reference = (await CurvatureSampleReference.Read())[$"surface-parameter-direction-{fixture}"];
        var found = surface.TryGetParameterDirection(new(.35, .65), new(x, y, z), out var direction);
        await Assert.That(found).IsEqualTo(reference[0] == 1);
        await Assert.That(direction.X).IsEqualTo(reference[1]).Within(1e-11);
        await Assert.That(direction.Y).IsEqualTo(reference[2]).Within(1e-11);
    }

    [Test]
    public async Task Should_preserve_direction_components_at_different_scales()
    {
        var support = new PlanarSurface3d(default, new(1e200, 0, 0), new(0, 2e-200, 0));
        var found = support.TryGetParameterDirection(default, new(1e200, 2e-200, 1), out var direction);
        await Assert.That(found).IsTrue();
        await Assert.That(direction).IsEqualTo(new Vector2d(1, 1));
        await Assert.That(support.TryGetParameterDirection(default, new(0, 1, 0), out _)).IsFalse();
    }
}
