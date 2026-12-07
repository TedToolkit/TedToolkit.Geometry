namespace TedToolkit.Geometry.Tests;

internal sealed class TrimmedFaceSilhouetteTests
{
    private const double Tolerance = 1e-6;
    private static readonly BrepFaceId Face = new(0);
    private static readonly PlaneProjection3d View = PlaneProjection3d.Parallel(default, new(1, 2, 3));

    [Test]
    public async Task Should_split_the_face_silhouette_at_the_inner_and_outer_loops()
    {
        var native = await Native();
        var body = HoledBowl();
        await Assert.That(body.TryGetFaceSilhouetteCurves(Face, View, Tolerance, .1, out var contours)).IsTrue();
        await Assert.That(contours.Length).IsEqualTo((int)native["silhouette-count"].Single());
        var search = new CurvePointSearchOptions(CurvePointQuery.Closest, SingleResult: true);
        foreach (var contour in contours)
        {
            await Assert.That(contour.Curve.DomainStart).IsEqualTo(contour.Parameters.DomainStart);
            await Assert.That(contour.Curve.DomainEnd).IsEqualTo(contour.Parameters.DomainEnd);
            var middle = contour.Parameters.Evaluate((contour.Parameters.DomainStart + contour.Parameters.DomainEnd) / 2);
            var row = native[middle.X > .5 ? "silhouette-0" : "silhouette-1"];
            for (var i = 2; i < row.Length; i += 8)
            {
                var spatial = new Point3d(row[i + 2], row[i + 3], row[i + 4]);
                var lifted = new Point3d(row[i + 5], row[i + 6], row[i + 7]);
                await Assert.That(contour.Curve.SolvePoint(spatial, search).Single().Distance).IsLessThan(2 * Tolerance);
                await Assert.That(contour.Curve.SolvePoint(lifted, search).Single().Distance).IsLessThan(2 * Tolerance);
            }
            for (var i = 0; i <= 12; i++)
            {
                var t = double.Lerp(contour.Curve.DomainStart, contour.Curve.DomainEnd, i / 12d);
                var uv = contour.Parameters.Evaluate(t);
                await Assert.That(body.ClassifyFaceUv(Face, uv, 2 * Tolerance).Location).IsNotEqualTo(BrepFacePointLocation.Outside);
                var point = body.GetFace(Face).Surface.Evaluate(uv.X, uv.Y);
                await Assert.That(point.OffsetFrom(contour.Curve.Evaluate(t)).Length).IsLessThan(1.25 * Tolerance);
            }
        }
    }

    [Test]
    public async Task Should_trim_authored_parameters_and_preserve_the_original_curve_domain()
    {
        var native = await Native();
        var body = HoledBowl();
        var surface = body.GetFace(Face).Surface;
        var trace = new CurveOnSurface(surface, ParameterLine(new(0, .75), new(1, .25)));
        var clipped = body.TrimCurveOnFace(Face, trace);
        await Assert.That(clipped.Length).IsEqualTo((int)native["crossing-count"].Single());
        for (var part = 0; part < clipped.Length; part++)
        {
            var row = native[$"crossing-{part}"];
            var curve = clipped[part];
            await Assert.That(curve.DomainStart).IsEqualTo(row[0]).Within(1e-10);
            await Assert.That(curve.DomainEnd).IsEqualTo(row[1]).Within(1e-10);
            for (var i = 0; i < 3; i++)
            {
                var t = double.Lerp(curve.DomainStart, curve.DomainEnd, i / 2d);
                var index = 2 + i * 8;
                var point = curve.Evaluate(t);
                await Assert.That(point.OffsetFrom(new(row[index + 5], row[index + 6], row[index + 7])).Length).IsLessThan(1e-10);
                await Assert.That(point.OffsetFrom(trace.Evaluate(t)).Length).IsLessThan(1e-11);
            }
        }
        var outside = new CurveOnSurface(surface, ParameterLine(new(.45, .5), new(.55, .5)));
        await Assert.That(body.TrimCurveOnFace(Face, outside).Length).IsEqualTo((int)native["hole-count"].Single());
    }

    [Test]
    public async Task Should_retain_a_coincident_boundary_span_and_skip_a_constant_curve()
    {
        var body = HoledBowl();
        var surface = body.GetFace(Face).Surface;
        var boundary = new CurveOnSurface(surface, ParameterLine(new(0, .4), new(1, .4)).Reparameterize(new(-2, 3)));
        var clipped = body.TrimCurveOnFace(Face, boundary);
        await Assert.That(clipped.Length).IsEqualTo(1);
        await Assert.That(clipped[0].DomainStart).IsEqualTo(-1.6).Within(1e-10);
        await Assert.That(clipped[0].DomainEnd).IsEqualTo(2.6).Within(1e-10);
        var constant = new CurveOnSurface(surface, ParameterLine(new(.2, .2), new(.2, .2)));
        await Assert.That(body.TrimCurveOnFace(Face, constant).Length).IsEqualTo(0);
        await Assert.That(() => body.TrimCurveOnFace(Face, boundary, new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments("closest", CurvePointQuery.Closest, .5, .5, .5)]
    [Arguments("farthest", CurvePointQuery.Farthest, -1, 2, .3)]
    public async Task Should_find_the_native_extremum_after_clipping_the_silhouette(string name, CurvePointQuery query,
        double x, double y, double z)
    {
        var native = await SolidCoreReference.ReadObservations("projected_silhouette_extrema",
            "TEDTOOLKIT_PROJECTED_SILHOUETTE_EXTREMA_REFERENCE");
        var row = native[name];
        var body = HoledBowl();
        var target = new Point3d(x, y, z);
        var normal = new Vector3d(1, 2, 3).Scale(1 / Math.Sqrt(14));
        var projection = PlaneProjection3d.Parallel(new(0, 0, 7), normal);
        await Assert.That(body.TryFindProjectedSilhouetteExtrema(Face, target, projection, new(query, 1e-7),
            Tolerance, out var results)).IsTrue();
        var hit = results.Single();
        var uv = hit.Start.SurfaceParameters;
        await Assert.That(uv.OffsetFrom(new(row[0], row[1])).Length).IsLessThan(2 * Tolerance);
        await Assert.That(hit.Start.Point.OffsetFrom(new(row[2], row[3], row[4])).Length).IsLessThan(2 * Tolerance);
        await Assert.That(hit.Distance).IsEqualTo(row[5]).Within(2 * Tolerance);
        await Assert.That(hit.Distance).IsEqualTo(hit.Start.Point.OffsetFrom(target).Cross(normal).Length).Within(1e-13);
        await Assert.That(hit.Start).IsEqualTo(hit.End);
        await Assert.That(hit.IsRange).IsFalse();
        await Assert.That(body.ClassifyFaceUv(Face, uv, 2 * Tolerance).Location).IsEqualTo(BrepFacePointLocation.Edge);
    }

    [Test]
    public async Task Should_apply_the_result_band_and_limit_across_separate_trimmed_pieces()
    {
        var body = HoledBowl();
        var projection = PlaneProjection3d.Parallel(default, new Vector3d(1, 2, 3).Scale(1 / Math.Sqrt(14)));
        var target = new Point3d(.5, .5, .5);
        var options = new CurvePointSearchOptions(DistanceTolerance: .01);
        await Assert.That(body.TryFindProjectedSilhouetteExtrema(Face, target, projection, options, Tolerance, out var all)).IsTrue();
        await Assert.That(all.Length).IsEqualTo(2);
        await Assert.That(all.Min(result => result.Start.SurfaceParameters.X)).IsLessThan(.5);
        await Assert.That(all.Max(result => result.Start.SurfaceParameters.X)).IsGreaterThan(.5);

        await Assert.That(body.TryFindProjectedSilhouetteExtrema(Face, target, projection, options with { SingleResult = true },
            Tolerance, out var single)).IsTrue();
        await Assert.That(single.Single()).IsEqualTo(all.MinBy(result => result.Distance));
        await Assert.That(body.TryFindProjectedSilhouetteExtrema(Face, target, projection, options with { DistanceLimit = 0 },
            Tolerance, out var rejected)).IsTrue();
        await Assert.That(rejected.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_distinguish_an_empty_search_from_an_invalid_projection_or_cancellation()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 1, 1);
        var xy = PlaneProjection3d.Parallel(default, new(0, 0, 1));
        await Assert.That(body.TryFindProjectedSilhouetteExtrema(Face, default, xy, default, Tolerance, out var empty)).IsTrue();
        await Assert.That(empty.Length).IsEqualTo(0);
        await Assert.That(body.TryFindProjectedSilhouetteExtrema(Face, default, View, default, Tolerance, out _)).IsFalse();
        await Assert.That(body.TryFindProjectedSilhouetteExtrema(Face, default, xy, new(CurvePointQuery.Normal),
            Tolerance, out _)).IsFalse();
        await Assert.That(() => body.TryFindProjectedSilhouetteExtrema(Face, default, xy, default, Tolerance, out _, new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_return_the_uv_endpoints_of_an_equidistant_silhouette_range()
    {
        // S(u,v) = (u, uv, v) has an entire silhouette at u = 0 when viewed along Z.
        var surface = new BSplineSurface(1, 1, [new(-1, -1, 1), new(-1, -2, 2), new(1, 1, 1), new(1, 2, 2)],
            [-1, -1, 1, 1], [1, 1, 2, 2]);
        var body = BrepPrimitives.CreateRectangularSplineSheet(surface, null);
        var xy = PlaneProjection3d.Parallel(default, new(0, 0, 1));
        var target = new Point3d(3, 4, -7);
        var options = new CurvePointSearchOptions(CurvePointQuery.Closest, DistanceTolerance: 1e-9);
        await Assert.That(body.TryFindProjectedSilhouetteExtrema(Face, target, xy, options, Tolerance, out var hits)).IsTrue();
        var range = hits.Single();
        await Assert.That(range.IsRange).IsTrue();
        await Assert.That(range.Distance).IsEqualTo(5).Within(1e-10);
        var start = range.Start.SurfaceParameters;
        var end = range.End.SurfaceParameters;
        await Assert.That(start.X).IsEqualTo(0).Within(1e-10);
        await Assert.That(end.X).IsEqualTo(0).Within(1e-10);
        await Assert.That(Math.Min(start.Y, end.Y)).IsEqualTo(1).Within(1e-10);
        await Assert.That(Math.Max(start.Y, end.Y)).IsEqualTo(2).Within(1e-10);
        await Assert.That(range.Start.Point).IsEqualTo(surface.Evaluate(start.X, start.Y));
        await Assert.That(range.End.Point).IsEqualTo(surface.Evaluate(end.X, end.Y));
    }

    internal static Brep HoledBowl(Bounds2d? outerBounds = null, bool withHole = true, bool remapChart = false,
        bool projectiveChart = false)
    {
        var surface = new BSplineSurface(2, 2,
            [new(0, 0, 0), new(0, .5, 0), new(0, 1, 1),
             new(.5, 0, 0), new(.5, .5, 0), new(.5, 1, 1),
             new(1, 0, 1), new(1, .5, 1), new(1, 1, 2)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var bounds = outerBounds ?? new Bounds2d(.08, .08, .92, .92);
        var outer = Loop([bounds.Min, new(bounds.Max.X, bounds.Min.Y), bounds.Max, new(bounds.Min.X, bounds.Max.Y)]);
        BrepLoop[] loops = withHole ? [outer, Loop([new(.42, .4), new(.42, .6), new(.58, .6), new(.58, .4)])] : [outer];
        var chart = remapChart ? surface.SwapUV().ReverseU().Reparameterize(new(2, -3, 6, 1)) : surface;
        if (projectiveChart)
            chart = new(2, 2, chart.ControlPoints, chart.KnotsU, chart.KnotsV, [1, 3, 9, 2, 6, 18, 4, 12, 36]);
        return new(vertices.ToArray(), edges.ToArray(), loops,
            [new(chart, Enumerable.Range(0, loops.Length).Select(i => new BrepLoopId(i)).ToArray())],
            [new(new(0), [new(Face, false), new(Face, true)])], [new(true, [new(0)])]);

        BrepLoop Loop(Point2d[] corners)
        {
            var offset = vertices.Count;
            vertices.AddRange(corners.Select(p => new BrepVertex(surface.Evaluate(p.X, p.Y))));
            var uses = new BrepEdgeUse[corners.Length];
            for (var i = 0; i < corners.Length; i++)
            {
                var next = (i + 1) % corners.Length;
                var a = corners[i];
                var b = corners[next];
                var middle = new Point3d((a.X + b.X) / 2, (a.Y + b.Y) / 2, a.X * b.X + a.Y * b.Y);
                var spatial = new BSplineCurve(2, [vertices[offset + i].Point, middle, vertices[offset + next].Point], [0, 0, 0, 1, 1, 1]);
                uses[i] = new(new(edges.Count), false, Trim(a, b));
                edges.Add(new(spatial, new(0, 1), new BrepVertexId(offset + i), new BrepVertexId(offset + next)));
            }
            return new(uses);
        }

        BSplineCurve Trim(Point2d a, Point2d b)
        {
            if (!remapChart)
                return ParameterLine(a, b);
            if (!projectiveChart)
                return ParameterLine(new(6 - 4 * a.Y, -3 + 4 * a.X), new(6 - 4 * b.Y, -3 + 4 * b.X));
            var uVaries = a.Y != b.Y;
            var (p, w0) = Project(a);
            var (q, w1) = Project(b);
            return new(1, [p, q], [0, 0, 1, 1], [w0, w1]);

            (Point3d, double) Project(Point2d point)
            {
                var u = 1 - point.Y;
                var v = point.X;
                var wu = 1 - .5 * u;
                var wv = 1 - 2d / 3 * v;
                return (new(2 + 2 * u / wu, -3 + 4 * v / 3 / wv, 0), uVaries ? wu : wv);
            }
        }
    }

    private static BSplineCurve ParameterLine(Point2d from, Point2d to) =>
        new(1, [new(from.X, from.Y, 0), new(to.X, to.Y, 0)], [0, 0, 1, 1]);

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("trimmed_face_silhouettes", "TEDTOOLKIT_TRIMMED_FACE_SILHOUETTES_REFERENCE");
}
