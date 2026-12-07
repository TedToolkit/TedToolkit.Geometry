namespace TedToolkit.Geometry.Tests;

internal sealed class BrepEdgeUseEvaluationTests
{
    private static readonly BrepFaceId Face = new(0);
    private static readonly BrepEdgeUseReference Bottom = new(Face, 0, 0, false);

    [Test]
    [Arguments("spatial-forward", .25, false)]
    [Arguments("spatial-backward", .75, true)]
    [Arguments("spatial-knot", .5, false)]
    [Arguments("spatial-stationary", 0d, false)]
    public async Task Should_keep_the_intrinsic_tangent_units_with_the_native_knot_and_traversal_sides(string fixture,
        double fraction, bool reversed)
    {
        var body = Rectangle(fixture);
        var use = body.GetLoopEdgeUse(new(Face, reversed), new(0), reversed ? 3 : 0);
        var row = (await CurvatureSampleReference.Read())[$"normalized-edge-use-{fixture}"];

        var (point, tangent) = body.EvaluateEdgeUseWithTangent(use, fraction);

        await Assert.That(point.OffsetFrom(new(row[0], row[1], row[2])).Length).IsLessThan(1e-12);
        await Assert.That(tangent.Subtract(new(row[3], row[4], row[5])).Length).IsLessThan(1e-12);
        await Assert.That(body.GetEdge(use.Edge).Interval).IsEqualTo(new ParameterInterval(2, 8));
    }

    [Test]
    [Arguments("uv-backward", .75, true, true, true, false)]
    [Arguments("uv-point", .25, false, false, true, false)]
    [Arguments("uv-project", .75, true, true, false, true)]
    [Arguments("uv-recover", .75, true, true, true, true)]
    public async Task Should_match_authored_recovered_and_projected_uv_evaluations(string fixture, double fraction, bool reverse,
        bool wantTangent, bool recover, bool missing)
    {
        var source = Rectangle(fixture, missing);
        var row = (await CurvatureSampleReference.Read())[$"normalized-edge-use-{fixture}"];

        var found = source.TryEvaluateEdgeUseUv(Bottom, new(Face, reverse), fraction, out var result,
            includeTangent: wantTangent, recoverMissingTrim: recover);

        await Assert.That(found).IsTrue();
        await Assert.That(result.Point.DistanceTo(new(row[0], row[1]))).IsLessThan(1e-10);
        await Assert.That(result.Tangent.HasValue).IsEqualTo(wantTangent);
        await Assert.That(result.IsProjected).IsEqualTo(missing && !recover);
        if (wantTangent)
        {
            await Assert.That(result.Tangent!.Value.X).IsEqualTo(row[3]).Within(1e-10);
            await Assert.That(result.Tangent!.Value.Y).IsEqualTo(row[4]).Within(1e-10);
        }
        if (missing)
            await Assert.That(source.GetLoop(new(0)).Edges[0].ParameterCurve).IsNull();
    }

    [Test]
    public async Task Should_keep_separate_charts_for_both_occurrences_of_the_same_seam()
    {
        var body = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var domain = body.GetFace(Face).Surface.ActiveSurfaceBounds;
        var results = new List<(BrepEdgeUseUvSample Sample, double TrimLength)>();
        foreach (var occurrence in body.GetRadialEdgeUses(new(0)).ToArray())
        {
            await Assert.That(body.TryEvaluateEdgeUseUv(occurrence, new(Face, false), .25, out var sample, includeTangent: true)).IsTrue();
            var trim = body.GetLoopTrim(new(Face, false), new(0), occurrence.TrimIndex).ParameterCurve;
            results.Add((sample, trim.DomainEnd - trim.DomainStart));
        }
        var ordered = results.OrderBy(x => x.Sample.Point.X).ToArray();
        var reference = await CurvatureSampleReference.Read();
        await Assert.That(ordered.Length).IsEqualTo(2);
        for (var i = 0; i < ordered.Length; i++)
        {
            var row = reference[$"normalized-edge-use-sphere-{i}"];
            var (sample, trimLength) = ordered[i];
            var tangent = sample.Tangent!.Value;
            await Assert.That((sample.Point.X - domain.Min.X) / domain.Width).IsEqualTo(row[0]).Within(1e-9);
            await Assert.That((sample.Point.Y - domain.Min.Y) / domain.Height).IsEqualTo(row[1]).Within(1e-9);
            await Assert.That(tangent.X * trimLength / domain.Width).IsEqualTo(row[2]).Within(1e-9);
            await Assert.That(tangent.Y * trimLength / domain.Height).IsEqualTo(row[3]).Within(1e-9);
            await Assert.That(sample.IsProjected).IsFalse();
        }
    }

    [Test]
    public async Task Should_project_a_pole_and_keep_its_remaining_tangent_component()
    {
        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var side = new BrepFaceUse(Face, false);
        var occurrence = sphere.GetRadialEdgeUses(new(0)).ToArray().MinBy(use =>
            sphere.EvaluateParameterTrim(sphere.GetLoopTrim(side, new(0), use.TrimIndex), .25).X);
        var trims = Enumerable.Range(0, sphere.GetLoop(new(0)).TrimCount).Select(i => sphere.GetLoopTrim(side, new(0), i)).ToArray();
        var spatial = sphere.GetEdge(new(0));
        var directed = new BrepEdgeUse(new(0), trims[occurrence.TrimIndex].IsReversed, trims[occurrence.TrimIndex].ParameterCurve);
        trims[occurrence.TrimIndex] = trims[occurrence.TrimIndex] with { ParameterCurve = null! };
        var body = new Brep(sphere.Vertices.ToArray(), [spatial], [new(trims)], sphere.Faces.ToArray(),
            sphere.Shells.ToArray(), sphere.Regions.ToArray());
        var row = (await CurvatureSampleReference.Read())["normalized-edge-use-pole-projection"];

        var found = body.TryEvaluateEdgeUseUv(occurrence, side, 0, out var result, includeTangent: true, recoverMissingTrim: false);

        await Assert.That(found).IsTrue();
        await Assert.That(result.IsProjected).IsTrue();
        var (point, tangent) = body.EvaluateEdgeUseWithTangent(directed, 0);
        await Assert.That(point.Z).IsEqualTo(row[0]).Within(1e-12);
        var (mapped, du, dv) = body.GetFace(Face).Surface.EvaluateWithDerivatives(result.Point.X, result.Point.Y);
        await Assert.That(mapped.OffsetFrom(point).Length).IsLessThan(1e-9);
        await Assert.That(result.Tangent!.Value.X).IsEqualTo(row[1]).Within(1e-12);
        await Assert.That(result.Tangent.Value.Y).IsEqualTo(tangent.Dot(dv)).Within(1e-10);
        await Assert.That(Math.Sign(result.Tangent.Value.Y)).IsEqualTo(Math.Sign(row[2]));
        await Assert.That(du.Length).IsLessThan(dv.Length);
    }

    [Test]
    public async Task Should_evaluate_retimed_and_singular_trims_directly()
    {
        var body = Rectangle("rectangle");
        var original = body.GetLoopTrim(new(Face, false), new(0), 0);
        var retimed = original with { IsReversed = true, ParameterCurve = ((BSplineCurve)original.ParameterCurve).Reparameterize(new(10, 13)) };
        var (point, tangent) = body.EvaluateParameterTrimWithTangent(retimed, .75);
        await Assert.That(point).IsEqualTo(new Point2d(1, 0));
        await Assert.That(tangent.X).IsEqualTo(-4d / 3).Within(1e-12);

        var sphere = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var singular = sphere.GetLoopTrim(new(Face, false), new(0), 0);
        var evaluated = sphere.EvaluateParameterTrimWithTangent(singular, .5);
        await Assert.That(singular.SingularVertex.HasValue).IsTrue();
        await Assert.That(evaluated.Tangent.X).IsGreaterThan(0);
        var mapped = sphere.GetFace(Face).Surface.Evaluate(evaluated.Point.X, evaluated.Point.Y);
        await Assert.That(mapped.OffsetFrom(sphere.GetVertex(singular.SingularVertex!.Value).Point).Length).IsLessThan(1e-12);
        await Assert.That(() => body.TryEvaluateEdgeUseUv(Bottom, new(Face, false), double.NaN, out _)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_read_the_first_spline_derivative_even_when_higher_orders_exceed_double_precision()
    {
        var body = Rectangle("rectangle");
        const double end = 1e-120;
        var curve = new BSplineCurve(3, [default, default, default, new(4, 0, 0)], [0, 0, 0, 0, end, end, end, end]);
        var edges = body.Edges.ToArray();
        edges[0] = edges[0] with { Curve = curve, Interval = new(0, end) };
        var source = new Brep(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray());
        var use = source.GetLoopEdgeUse(new(Face, false), new(0), 0);

        var (point, tangent) = source.EvaluateEdgeUseWithTangent(use, .5);

        await Assert.That(point.X).IsEqualTo(.5).Within(1e-12);
        await Assert.That(tangent.X * end).IsEqualTo(3).Within(1e-12);
    }

    private static Brep Rectangle(string fixture, bool missing = false)
    {
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0));
        var basis = BrepPrimitives.CreatePlanarRectangle(plane, new(0, 0, 4, 3));
        var bottom = fixture switch
        {
            "spatial-knot" => new BSplineCurve(1, [default, new(1, 0, 0), new(4, 0, 0)], [2, 2, 5, 8, 8]),
            "spatial-stationary" => new BSplineCurve(2, [default, default, new(4, 0, 0)], [2, 2, 2, 8, 8, 8]),
            _ => new BSplineCurve(1, [default, new(4, 0, 0)], [2, 2, 8, 8]),
        };
        var edges = basis.Edges.ToArray();
        edges[0] = edges[0] with { Curve = bottom, Interval = new(2, 8) };
        var trims = basis.Loops[0].Edges.ToArray();
        trims[0] = trims[0] with { ParameterCurve = missing ? null! : bottom };
        return new(basis.Vertices.ToArray(), edges, [new(trims)], basis.Faces.ToArray(), basis.Shells.ToArray(), basis.Regions.ToArray());
    }
}
