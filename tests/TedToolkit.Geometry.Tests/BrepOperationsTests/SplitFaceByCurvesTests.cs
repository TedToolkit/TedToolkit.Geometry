using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplitFaceByCurvesTests
{
    /// <summary>Checks the face fragments, interior witnesses, and topology against the pinned Rust geometry.</summary>
    [Test]
    [Arguments("square")]
    [Arguments("across")]
    [Arguments("cross")]
    [Arguments("circle")]
    [Arguments("slit")]
    [Arguments("away")]
    [Arguments("dangling")]
    public async Task Should_match_the_pinned_trim_regions(string scenario)
    {
        var source = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 20, 20);
        var record = BrepConverter.ToRecord(source);
        var across = new LineSegment3d(new(-5, 10, 5), new(25, 10, 5));
        var cutters = scenario switch
        {
            "square" => Project(Square(5)),
            "across" => Project([across]),
            "cross" => Project([across, new(new(10, -5, 5), new(10, 25, 5))]),
            "slit" => Project([new(new(5, 10, 5), new(15, 10, 5))]),
            "dangling" => Project([across, new(new(10, 10, 5), new(10, 15, 5))]),
            "away" => [CurveConverter.ToRecord(new LineSegment3d(new(30, 30, 0), new(40, 30, 0)))],
            _ => [CurveConverter.ToRecord(new Circle3d(Frame3d.Identity.Translate(new(10, 10, 0)), 4))],
        };
        var native = (await CurvatureSampleReference.Read())[$"trim-face-{scenario}"];
        var split = BrepOperations.SplitFaceByCurves(record, new(0), cutters);
        await Assert.That(source.Faces.Length).IsEqualTo(1);
        if (native[0] == 0)
        {
            await Assert.That(split.HasValue).IsFalse();
            return;
        }

        var (result, regions) = split!.Value;
        var body = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(regions.Length).IsEqualTo((int)native[0]);
        await RemoveFacesTests.CheckMeasures(body, native[1..5]);
        var ordered = regions.OrderBy(region => RegionOf(region.Interior)).ToArray();
        for (var i = 0; i < ordered.Length; i++)
        {
            var region = ordered[i];
            await Assert.That(RegionOf(region.Interior)).IsEqualTo((int)native[5 + 2 * i]);
            await Assert.That(body.GetFaceArea(region.Face, relativeTolerance: 1e-8)).IsEqualTo(native[6 + 2 * i]).Within(1e-6);
            var hit = body.ClosestPointOnFace(region.Face, region.Interior);
            await Assert.That(hit?.Distance ?? double.PositiveInfinity).IsLessThanOrEqualTo(1e-8);
            await Assert.That(hit?.SurfaceParameters.HasValue == true).IsTrue();
            await Assert.That(body.ClassifyFaceUv(region.Face, hit!.Value.SurfaceParameters!.Value).Location)
                .IsEqualTo(BrepFacePointLocation.Interior);
        }

        CurveRecord[] Project(LineSegment3d[] lines) => lines.SelectMany(line =>
            source.ProjectCurve(line, new(0, 0, -1), faces: [new(0)], tolerance: 1e-6))
            .Select(piece => CurveConverter.ToRecord(piece.Curve)).ToArray();

        int RegionOf(Point3d p) => scenario switch
        {
            "square" => p.X is > 5 and < 15 && p.Y is > 5 and < 15 ? 1 : 0,
            "circle" => double.Hypot(p.X - 10, p.Y - 10) < 4 ? 1 : 0,
            "across" => p.Y > 10 ? 1 : 0,
            _ => (p.X > 10 ? 1 : 0) + (p.Y > 10 ? 2 : 0),
        };
    }

    /// <summary>Checks the face, curve selection, tolerance, and cancellation contracts.</summary>
    [Test]
    public async Task Should_reject_invalid_cut_requests()
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 20, 20);
        ICurve3d[] cutters = [new LineSegment3d(new(0, 10, 0), new(20, 10, 0))];
        await Assert.That(() => body.SplitFaceByCurves(new(1), cutters)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.SplitFaceByCurves(new(0), [])).Throws<ArgumentException>();
        await Assert.That(() => body.SplitFaceByCurves(new(0), cutters, double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.SplitFaceByCurves(new(0), cutters, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.SplitFaceByCurves(new(0), cutters, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    /// <summary>Checks a solid face split replaces the incident edges on both faces and preserves the enclosed volume.</summary>
    [Test]
    public async Task Should_split_shared_edges_without_opening_the_solid()
    {
        var solid = BrepPrimitives.CreateBox(Frame3d.Identity, 20, 20, 2);
        var face = solid.ClassifyPoint(new(10, 10, 2)).Boundary!.Value.Face!.Value;
        var cut = solid.SplitFaceByCurves(face, [new LineSegment3d(new(-5, 10, 2), new(25, 10, 2))])!.Value;
        await Assert.That(cut.Regions.Length).IsEqualTo(2);
        await RemoveFacesTests.CheckMeasures(cut.Body, [7, 15, 10, 960]);
        await Assert.That(cut.Body.IsManifoldSolid).IsTrue();
        await Assert.That(cut.Body.GetVolume()).IsEqualTo(800).Within(1e-7);
    }

    /// <summary>Checks open curved and isoparametric cuts after clipping, including a branch listed before its parent cut.</summary>
    [Test]
    [Arguments("cubic")]
    [Arguments("cubic-branch-first")]
    [Arguments("disk")]
    [Arguments("saddle")]
    public async Task Should_match_the_native_open_sections(string scenario)
    {
        var cubic = new BSplineCurve(3, [new(-4, 2, 0), new(4, 3, 0), new(16, 11, 0), new(24, 14, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var source = scenario switch
        {
            "disk" => BrepPrimitives.CreatePlanarCircle(Frame3d.Identity, 5),
            "saddle" => BrepPrimitives.CreateSplineSheetGrid(new(1, 1,
                [new(-1, -1, 1), new(-1, 1, -1), new(1, -1, -1), new(1, 1, 1)], [0, 0, 1, 1], [0, 0, 1, 1]), [], []),
            _ => BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 20, 20),
        };
        ICurve3d[] cutters = scenario switch
        {
            "disk" => [new LineSegment3d(new(-8, 1, 0), new(8, 1, 0))],
            "saddle" => [new LineSegment3d(new(0, -1, 0), new(0, 1, 0))],
            "cubic-branch-first" => [new LineSegment3d(new(10, 7.25, 0), new(10, 20, 0)), cubic],
            _ => [cubic],
        };
        var records = cutters.Select(CurveConverter.ToRecord).ToArray();
        var cut = BrepOperations.SplitFaceByCurves(BrepConverter.ToRecord(source), new(0), records);
        await Assert.That(cut.HasValue).IsTrue();
        var (record, regions) = cut!.Value;
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var reference = await CurvatureSampleReference.Read();
        var native = reference[$"trim-open-{scenario}"];
        await Assert.That(regions.Length).IsEqualTo((int)native[0]);
        await RemoveFacesTests.CheckMeasures(body, native[1..5]);
        var areas = regions.Select(region => body.GetFaceArea(region.Face, relativeTolerance: 1e-8)).Order().ToArray();
        for (var i = 0; i < areas.Length; i++)
            await Assert.That(areas[i]).IsEqualTo(native[5 + i]).Within(1e-6);

        if (scenario.StartsWith("cubic", StringComparison.Ordinal))
        {
            var edges = body.Edges.ToArray().Where(edge => edge.Curve is BSplineCurve { Degree: 3 }).ToArray();
            await Assert.That(edges.Length).IsEqualTo(scenario == "cubic" ? 1 : 2);
            foreach (var edge in edges)
            {
                var at = edge.Interval.Midpoint;
                await Assert.That(edge.Curve.Evaluate(at).OffsetFrom(cubic.Evaluate(at)).Length).IsLessThanOrEqualTo(1e-10);
            }
        }
        else if (scenario == "saddle")
        {
            var negative = regions.Single(region => region.Interior.X < 0);
            var retained = BrepOperations.RemoveFaces(record, [negative.Face]);
            var actual = BrepOperations.GetPrincipalCurvatures(retained, [new(-1, 0, 0)]).Single();
            var values = reference["trim-open-saddle-keep"];
            await Assert.That(actual.HasValue).IsTrue();
            await Assert.That(actual!.Value.MaximumPrincipalCurvature).IsEqualTo(values[0]).Within(1e-7);
            await Assert.That(actual.Value.MinimumPrincipalCurvature).IsEqualTo(values[1]).Within(1e-7);
            await Assert.That(actual.Value.GaussianCurvature).IsEqualTo(values[2]).Within(1e-7);
            await Assert.That(actual.Value.MeanCurvature).IsEqualTo(values[3]).Within(1e-7);
        }
    }

    /// <summary>Checks endpoint-connected paths preserve real edges and junctions when no individual curve partitions the face.</summary>
    [Test]
    [Arguments("chain")]
    [Arguments("chain-with-branch")]
    [Arguments("loop-pair")]
    [Arguments("chain-dangling")]
    public async Task Should_match_the_native_connected_trim_paths(string scenario)
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 20, 20);
        var first = new BSplineCurve(3, [new(-4, 3, 0), new(2, 4, 0), new(6, 6, 0), new(10, 9, 0)],
            [2, 2, 2, 2, 4, 4, 4, 4]);
        var second = new BSplineCurve(3, [new(24, 12, 0), new(20, 14, 0), new(14, 13, 0), new(10, 9, 0)],
            [-3, -3, -3, -3, 5, 5, 5, 5]);
        var upper = new BSplineCurve(2, [new(5, 10, 0), new(10, 16, 0), new(15, 10, 0)], [0, 0, 0, 1, 1, 1], [1, .8, 1]);
        var lower = new BSplineCurve(2, [new(5, 10, 0), new(10, 4, 0), new(15, 10, 0)], [0, 0, 0, 1, 1, 1], [1, .8, 1]);
        ICurve3d[] cutters = scenario switch
        {
            "chain-with-branch" => [new LineSegment3d(new(10, 9, 0), new(10, 20, 0)), second, first],
            "chain-dangling" => [first, second, new LineSegment3d(new(10, 9, 0), new(10, 13, 0))],
            "loop-pair" => [upper, lower],
            _ => [first, second],
        };
        var source = BrepConverter.ToRecord(body);
        var cut = BrepOperations.SplitFaceByCurves(source, new(0), cutters.Select(CurveConverter.ToRecord).ToArray());
        var native = (await CurvatureSampleReference.Read())[$"trim-open-{scenario}"];
        if (scenario == "chain-dangling")
        {
            await Assert.That(cut.HasValue).IsFalse();
            await RemoveFacesTests.CheckMeasures(BrepConverter.ToKernel(source, validateTopology: true), native);
            return;
        }
        await Assert.That(cut.HasValue).IsTrue();
        var (record, regions) = cut!.Value;
        var result = BrepConverter.ToKernel(record, validateTopology: true);
        await Assert.That(regions.Length).IsEqualTo((int)native[0]);
        await RemoveFacesTests.CheckMeasures(result, native[1..5]);
        var areas = regions.Select(region => result.GetFaceArea(region.Face, relativeTolerance: 1e-8)).Order().ToArray();
        for (var i = 0; i < areas.Length; i++)
            await Assert.That(areas[i]).IsEqualTo(native[i + 5]).Within(1e-6);

        var seams = result.Edges.ToArray().Select((edge, index) => (Edge: edge, Id: new BrepEdgeId(index)))
            .Where(item => item.Edge.Curve is BSplineCurve { Degree: > 1 }).ToArray();
        var candidates = scenario == "loop-pair" ? new[] { upper, lower } : new[] { first, second };
        await Assert.That(seams.Length).IsEqualTo(2);
        foreach (var (edge, id) in seams)
        {
            var range = edge.Interval;
            var samples = new[] { .25, .5, .75 };
            var distance = candidates.Where(curve => range.Min >= curve.DomainStart && range.Max <= curve.DomainEnd)
                .Min(curve => Math.Min(SampleError(curve, false), SampleError(curve, true)));
            await Assert.That(distance).IsLessThanOrEqualTo(1e-9);
            await Assert.That(result.GetRadialEdgeUses(id).Length).IsEqualTo(2);

            double SampleError(BSplineCurve curve, bool reversed) => samples.Max(fraction => edge.Curve.Evaluate(range.Evaluate(fraction))
                .OffsetFrom(curve.Evaluate(range.Evaluate(reversed ? 1 - fraction : fraction))).Length);
        }
        await Assert.That(source.Faces.Length).IsEqualTo(1);
    }

    /// <summary>Checks isolated inter-guide contacts and preserves the single traversal of an open self-crossing cutter.</summary>
    [Test]
    [Arguments("interior-crossings")]
    [Arguments("interior-crossings-reversed")]
    [Arguments("self-cross")]
    public async Task Should_match_the_pinned_curved_crossings(string scenario)
    {
        var body = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 20, 20);
        BSplineCurve[] curves = scenario == "self-cross"
            ? [Cubic(new(0, 5, 0), new(40, 17, 0), new(-20, 17, 0), new(20, 5, 0))]
            : [Cubic(new(0, 8, 0), new(6, 4, 0), new(34d / 3, 32d / 3, 0), new(12, 12, 0)),
                Cubic(new(20, 12, 0), new(14, 16, 0), new(26d / 3, 28d / 3, 0), new(8, 8, 0))];
        if (scenario == "interior-crossings-reversed")
            Array.Reverse(curves);
        var source = BrepConverter.ToRecordWithRadialUses(body);
        var result = BrepOperations.SplitFaceByCurves(source, new(0), curves.Select(CurveConverter.ToRecord).ToArray());
        await Assert.That(result.HasValue).IsTrue();
        var (record, regions) = result!.Value;
        var split = BrepConverter.ToKernel(record, validateTopology: true);
        var native = (await CurvatureSampleReference.Read())[$"trim-open-{scenario}"];
        await Assert.That(regions.Length).IsEqualTo((int)native[0]);
        await RemoveFacesTests.CheckMeasures(split, native[1..5]);
        var areas = regions.Select(region => split.GetFaceArea(region.Face, relativeTolerance: 1e-8)).Order().ToArray();
        for (var i = 0; i < areas.Length; i++)
            await Assert.That(areas[i]).IsEqualTo(native[5 + i]).Within(1e-6);

        var seams = split.Edges.ToArray().Where(edge => edge.Curve is BSplineCurve { Degree: 3 }).ToArray();
        if (scenario == "self-cross")
        {
            await Assert.That(seams.Length).IsEqualTo(1);
            await Assert.That(seams[0].Interval == new ParameterInterval(0, 1)).IsTrue();
            var intersection = ((BSplineCurve)seams[0].Curve).IntersectSelf(1e-10).Points.Single();
            await Assert.That(intersection.FirstPoint.X).IsEqualTo(10).Within(1e-9);
            await Assert.That(intersection.FirstPoint.Y).IsEqualTo(8.6).Within(1e-9);
            await Assert.That(intersection.Contact.Kind).IsEqualTo(CurveIntersectionContactKind.Crossing);
        }
        else
        {
            await Assert.That(seams.Length).IsEqualTo(4);
            foreach (var site in new Point3d[] { new(8, 8, 0), new(12, 12, 0) })
            {
                var sites = split.Vertices.ToArray().Select((vertex, index) => (vertex.Point, Id: new BrepVertexId(index)))
                    .Where(vertex => vertex.Point.OffsetFrom(site).Length <= 1e-9).ToArray();
                await Assert.That(sites.Length).IsEqualTo(1);
                var id = sites[0].Id;
                await Assert.That(seams.Count(edge => edge.StartVertex == id || edge.EndVertex == id)).IsEqualTo(3);
            }
        }
        await Assert.That(source.Faces.Length).IsEqualTo(1);

        static BSplineCurve Cubic(Point3d a, Point3d b, Point3d c, Point3d d) => new(3, [a, b, c, d], [0, 0, 0, 0, 1, 1, 1, 1]);
    }

    /// <summary>Checks coincident cutter portions share a single edge and an interior duplicate leaves no cut.</summary>
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_match_the_pinned_overlapping_curves(bool reachesBoundary)
    {
        var source = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 20, 20);
        var cubic = new BSplineCurve(3, [new(-4, 2, 0), new(4, 3, 0), new(16, 11, 0), new(24, 14, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var interior = new BSplineCurve(2, [new(3, 3, 0), new(7, 4, 0), new(10, 8, 0)], [0, 0, 0, 1, 1, 1], [1, .8, 1]);
        BSplineCurve[] cutters = reachesBoundary ? [cubic.Extract(new(0, .75)), cubic.Extract(new(.25, 1))] : [interior, interior];
        var result = BrepOperations.SplitFaceByCurves(BrepConverter.ToRecordWithRadialUses(source), new(0),
            cutters.Select(CurveConverter.ToRecord).ToArray());
        var reference = await CurvatureSampleReference.Read();
        if (!reachesBoundary)
        {
            await Assert.That(result.HasValue).IsFalse();
            await RemoveFacesTests.CheckMeasures(source, reference["trim-open-overlap-slit"]);
            return;
        }

        await Assert.That(result.HasValue).IsTrue();
        var (record, regions) = result!.Value;
        var split = BrepConverter.ToKernel(record, validateTopology: true);
        var native = reference["trim-open-overlap"];
        await Assert.That(regions.Length).IsEqualTo((int)native[0]);
        await RemoveFacesTests.CheckMeasures(split, native[1..5]);
        var areas = regions.Select(region => split.GetFaceArea(region.Face, relativeTolerance: 1e-8)).Order().ToArray();
        for (var i = 0; i < areas.Length; i++)
            await Assert.That(areas[i]).IsEqualTo(native[5 + i]).Within(1e-6);

        var overlapping = split.Edges.ToArray().Single(edge => edge.Curve is BSplineCurve { Degree: 3 } && edge.Interval.Contains(.5));
        await Assert.That(overlapping.Interval.Min).IsEqualTo(.25).Within(1e-9);
        await Assert.That(overlapping.Interval.Max).IsEqualTo(.75).Within(1e-9);
        await Assert.That(overlapping.Curve.Evaluate(.5).OffsetFrom(cubic.Evaluate(.5)).Length).IsLessThanOrEqualTo(1e-9);
    }

    /// <summary>Checks seam contacts use one vertex for two UV sectors and retain the phase of a shifted circular cutter.</summary>
    [Test]
    [Arguments("ring")]
    [Arguments("ring-shifted")]
    [Arguments("ring-reversed")]
    [Arguments("rings")]
    [Arguments("seam")]
    [Arguments("generator")]
    [Arguments("arc-ring")]
    [Arguments("arc-slit")]
    [Arguments("frustum")]
    public async Task Should_match_the_pinned_periodic_wall_cuts(string scenario)
    {
        var source = scenario == "frustum" ? BrepPrimitives.CreateCone(Frame3d.Identity, 3, 1, 4) :
            BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 5);
        var face = new BrepFaceId(Array.FindIndex(source.Faces.ToArray(), candidate => candidate.SurfaceLabel is CylinderFaceLabel or ConeFaceLabel));
        var identity = Frame3d.Identity;
        var shifted = identity.Rotate(new(0, 0, 1), Math.PI / 2);
        var reversed = identity.Rotate(new(1, 0, 0), Math.PI);
        ICurve3d[] cuts = scenario switch
        {
            "ring-shifted" => [Ring(2, shifted)],
            "ring-reversed" => [Ring(2, reversed)],
            "rings" => [Ring(3, identity), Ring(1, identity)],
            "seam" => [new LineSegment3d(new(3, 0, 0), new(3, 0, 5))],
            "generator" => [new LineSegment3d(new(0, 3, 0), new(0, 3, 5))],
            "arc-ring" => [Arc(1.5 * Math.PI, 3 * Math.PI), Arc(Math.PI, 1.5 * Math.PI)],
            "arc-slit" => [Arc(1.5 * Math.PI, 3 * Math.PI)],
            "frustum" => [new Circle3d(identity.Translate(new(0, 0, 2)), 2)],
            _ => [Ring(2, identity)],
        };
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var result = BrepOperations.SplitFaceByCurves(record, face, cuts.Select(CurveConverter.ToRecord).ToArray());
        var native = (await CurvatureSampleReference.Read())[$"trim-periodic-{scenario}"];
        await Assert.That(record.Faces.Length).IsEqualTo(3);
        if (native[0] == 0)
        {
            await Assert.That(result.HasValue).IsFalse();
            return;
        }
        await Assert.That(result.HasValue).IsTrue();
        var (edited, regions) = result!.Value;
        var split = BrepConverter.ToKernel(edited, validateTopology: true);
        await Assert.That(split.IsManifoldSolid).IsTrue();
        await RemoveFacesTests.CheckMeasures(split, native[1..5]);
        await Assert.That(split.GetVolume(relativeTolerance: 1e-8)).IsEqualTo(native[5]).Within(1e-6);
        await Assert.That(regions.Length).IsEqualTo((int)native[0]);
        var areas = regions.Select(region => split.GetFaceArea(region.Face, relativeTolerance: 1e-8)).Order().ToArray();
        var expected = native.Skip(6).Take(regions.Length).Order().ToArray();
        for (var i = 0; i < areas.Length; i++)
            await Assert.That(areas[i]).IsEqualTo(expected[i]).Within(1e-6);
        var heights = split.Vertices.ToArray().Select(vertex => vertex.Point.Z).Order().ToArray();
        for (var i = 0; i < heights.Length; i++)
            await Assert.That(heights[i]).IsEqualTo(native[6 + regions.Length + i]).Within(1e-8);
        if (scenario == "ring-shifted")
            await Assert.That(split.Vertices.ToArray().Count(vertex => vertex.Point.OffsetFrom(new(0, 3, 2)).Length < 1e-8)).IsEqualTo(1);
        if (scenario == "arc-ring")
            foreach (var expectedPoint in new Point3d[] { new(-3, 0, 2), new(0, -3, 2), new(3, 0, 2) })
                await Assert.That(split.Vertices.ToArray().Count(vertex => vertex.Point.OffsetFrom(expectedPoint).Length < 1e-8)).IsEqualTo(1);
        foreach (var region in regions)
        {
            var wall = split.GetFace(region.Face);
            foreach (var loopId in wall.Loops.ToArray())
            {
                var loop = split.GetLoop(loopId);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    var edge = split.GetEdge(trim.Edge!.Value);
                    var parameters = trim.ParameterCurve;
                    var uv = parameters.Evaluate(double.Lerp(parameters.DomainStart, parameters.DomainEnd, .37));
                    var point = edge.Curve.Evaluate(edge.Interval.Evaluate(.37));
                    await Assert.That(wall.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length).IsLessThanOrEqualTo(1e-8);
                }
            }
        }

        static Circle3d Ring(double z, Frame3d frame) => new(frame.Translate(new(0, 0, z)), 3);

        static BSplineCurve Arc(double start, double end) => new CircularArc3d(Ring(2, Frame3d.Identity), start, end).ToBSplineCurve();
    }

    internal static LineSegment3d[] Square(double z) =>
    [
        new(new(5, 5, z), new(15, 5, z)), new(new(15, 5, z), new(15, 15, z)),
        new(new(15, 15, z), new(5, 15, z)), new(new(5, 15, z), new(5, 5, z)),
    ];
}
