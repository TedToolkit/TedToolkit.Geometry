namespace TedToolkit.Geometry.Tests;

internal sealed class BrepFaceBoundaryCurveTests
{
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("bowl-forward", false, false)]
    [Arguments("bowl-reversed", true, false)]
    [Arguments("bowl-recovered", false, true)]
    public async Task Should_match_native_winding_edge_geometry_and_vertex_loops(string fixture, bool reversed, bool recover)
    {
        var point = new Point3d(.2, .25, .1025);
        var source = TrimmedFaceSilhouetteTests.HoledBowl().WithFaceVertexLoops([(Face, new(point))], CancellationToken.None);
        if (recover)
        {
            var outer = source.GetLoop(new(0)).Edges.ToArray();
            outer[0] = outer[0] with { ParameterCurve = null! };
            source = ReplaceOuterLoop(source, new(outer));
        }
        var use = new BrepFaceUse(Face, reversed);
        var reference = (await CurvatureSampleReference.Read())[$"face-boundary-curves-{fixture}"];

        var boundaries = source.GetFaceBoundaryCurves(use);

        await Assert.That(boundaries.Length).IsEqualTo((int)(reference[0] + reference[1]));
        await Assert.That(boundaries.Select(loop => loop.Id).SequenceEqual(source.GetFace(Face).Loops.ToArray())).IsTrue();
        var spatialCount = 0;
        for (var i = 0; i < (int)reference[0]; i++)
        {
            var curves = boundaries[i].Curves.ToArray();
            var offset = 4 + 4 * i;
            var (area, chordTotal, _) = Measure(curves);
            await Assert.That(curves.Length).IsEqualTo((int)reference[offset]);
            await Assert.That(area).IsEqualTo(reference[offset + 1]).Within(1e-8);
            await Assert.That(chordTotal).IsEqualTo(reference[offset + 2]).Within(1e-8);
            for (var j = 0; j < curves.Length; j++)
            {
                var actual = curves[j];
                var expected = source.GetLoopEdgeUse(use, boundaries[i].Id, j);
                await Assert.That(actual.Edge).IsEqualTo(expected.Edge);
                await Assert.That(actual.IsReversed).IsEqualTo(expected.IsReversed);
                await Assert.That(actual.Spatial!.Value.Interval).IsEqualTo(source.GetEdge(expected.Edge).Interval);
                var uv = At(actual, .37);
                var model = source.GetFace(Face).Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(model.OffsetFrom(source.EvaluateEdgeUse(expected, .37)).Length).IsLessThan(1e-7);
                spatialCount++;
            }
        }
        await Assert.That(spatialCount).IsEqualTo((int)reference[3]);
        await Assert.That(boundaries[^1].Curves.IsEmpty).IsTrue();
        var vertexPosition = new Point3d(reference[^3], reference[^2], reference[^1]);
        await Assert.That(boundaries[^1].VertexPoint).IsEqualTo(vertexPosition);
        await Assert.That(source.GetVertex(boundaries[^1].Vertex!.Value).Point).IsEqualTo(vertexPosition);
        if (recover)
            await Assert.That(source.GetLoop(new(0)).Edges[0].ParameterCurve).IsNull();
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_fill_only_uv_only_gaps_at_spherical_poles(bool reversed)
    {
        var authored = BrepPrimitives.CreateSphere(Frame3d.Identity, 2);
        var source = ReplaceOuterLoop(authored, new(authored.GetLoop(new(0)).Edges.ToArray()));
        var use = new BrepFaceUse(Face, reversed);
        var reference = await CurvatureSampleReference.Read();
        var pairedNative = reference["face-boundary-curves-sphere-paired"];
        var parametersNative = reference["face-boundary-curves-sphere-uv"];
        var support = source.GetFace(Face).Surface;

        var paired = source.GetFaceBoundaryCurves(use).Single().Curves.ToArray();
        var parameters = source.GetFaceBoundaryCurves(use, BrepFaceBoundaryCurveMode.Parameter).Single().Curves.ToArray();
        var spatial = source.GetFaceBoundaryCurves(use, BrepFaceBoundaryCurveMode.Spatial).Single().Curves.ToArray();
        var explicitTrims = authored.GetFaceBoundaryCurves(use).Single().Curves.ToArray();

        await Assert.That(paired.Length).IsEqualTo((int)pairedNative[4]);
        var (pairedArea, length, _) = Measure(paired, support.ActiveSurfaceBounds);
        var (uvArea, _, gapLength) = Measure(parameters, support.ActiveSurfaceBounds);
        var orientation = reversed ? -1 : 1;
        await Assert.That(pairedArea).IsEqualTo(orientation * pairedNative[5]).Within(1e-12);
        await Assert.That(length).IsEqualTo(pairedNative[6]).Within(1e-12);
        await Assert.That(parameters.Length).IsEqualTo((int)parametersNative[4]);
        await Assert.That(parameters.Count(item => item.IsGapConnector)).IsEqualTo((int)parametersNative[2]);
        await Assert.That(uvArea).IsEqualTo(orientation * parametersNative[5]).Within(1e-12);
        await Assert.That(gapLength).IsEqualTo(parametersNative[7]).Within(1e-12);
        await Assert.That(paired.All(item => item.Edge.HasValue && !item.IsGapConnector)).IsTrue();
        await Assert.That(parameters.All(item => item.Spatial is null)).IsTrue();
        await Assert.That(spatial.All(item => item.Spatial.HasValue && item.Parameters is null)).IsTrue();
        await Assert.That(spatial.Select(item => item.Edge).SequenceEqual(paired.Select(item => item.Edge))).IsTrue();
        await Assert.That(explicitTrims.Count(item => item.SingularVertex.HasValue)).IsEqualTo((int)parametersNative[2]);
        await Assert.That(explicitTrims.All(item => !item.IsGapConnector)).IsTrue();

        for (var i = 0; i < parameters.Length; i++)
        {
            var curve = parameters[i];
            var start = At(curve, 0);
            var end = At(curve, 1);
            await Assert.That(end.DistanceTo(At(parameters[(i + 1) % parameters.Length], 0))).IsLessThan(1e-12);
            if (curve.IsGapConnector)
                await Assert.That(support.Evaluate(start.X, start.Y).OffsetFrom(support.Evaluate(end.X, end.Y)).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    public async Task Should_keep_a_bounded_spatial_edge_and_validate_the_request()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var original = body.GetEdge(new(0));
        var edges = body.Edges.ToArray();
        var line = new Line3d(original.Curve.Evaluate(original.Interval.Min),
            original.Curve.Evaluate(original.Interval.Max).OffsetFrom(original.Curve.Evaluate(original.Interval.Min)));
        edges[0] = original with { Curve = line, Interval = new(0, 1) };
        var source = new Brep(body.Vertices.ToArray(), edges, body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray());

        var curves = source.GetFaceBoundaryCurves(new(Face, false), BrepFaceBoundaryCurveMode.Spatial).Single().Curves.ToArray();

        await Assert.That(curves.Single(item => item.Edge == new BrepEdgeId(0)).Spatial!.Value.Interval).IsEqualTo(new ParameterInterval(0, 1));
        await Assert.That(() => source.GetFaceBoundaryCurves(new(Face, false), 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => source.GetFaceBoundaryCurves(new(Face, false), cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static Brep ReplaceOuterLoop(Brep source, BrepLoop loop)
    {
        var loops = source.Loops.ToArray();
        loops[0] = loop;
        return new(source.Vertices.ToArray(), source.Edges.ToArray(), loops, source.Faces.ToArray(),
            source.Shells.ToArray(), source.Regions.ToArray());
    }

    private static Point2d At(BrepFaceBoundaryCurve occurrence, double fraction)
    {
        var curve = occurrence.Parameters!;
        var directed = occurrence.IsReversed ? 1 - fraction : fraction;
        return curve.Evaluate(double.Lerp(curve.DomainStart, curve.DomainEnd, directed),
            directed == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
    }

    private static (double Area, double Chords, double Gaps) Measure(BrepFaceBoundaryCurve[] curves, Bounds2d? normalize = null)
    {
        double area = 0, chords = 0, gaps = 0;
        foreach (var item in curves)
        {
            var a = Normalize(At(item, 0));
            var b = Normalize(At(item, 1));
            area += (a.X * b.Y - a.Y * b.X) / 2;
            if (item.Spatial is { } edge)
                chords += edge.Curve.Evaluate(edge.Interval.Max, SplineKnotSide.Left)
                    .OffsetFrom(edge.Curve.Evaluate(edge.Interval.Min)).Length;
            if (item.IsGapConnector)
                gaps += a.DistanceTo(b);
        }
        return (area, chords, gaps);

        Point2d Normalize(Point2d point) => normalize is { } domain ?
            new((point.X - domain.Min.X) / domain.Width, (point.Y - domain.Min.Y) / domain.Height) : point;
    }
}
