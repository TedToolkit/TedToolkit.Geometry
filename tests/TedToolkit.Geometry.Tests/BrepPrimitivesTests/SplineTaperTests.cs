using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Convert.Step;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Record.Step;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SplineTaperTests
{
    private const double Tolerance = 1e-6;
    private const double Length = 40;

    [Test]
    [Arguments("bezier", false)]
    [Arguments("cubic-spline", true)]
    [Arguments("general-spline", false)]
    [Arguments("rational-spline", true)]
    [Arguments("stations", false)]
    [Arguments("linear-spline", true)]
    [Arguments("quadratic-peak", false)]
    public async Task Should_round_an_edge_between_two_original_tip_vertices(string representation, bool reverse)
    {
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 20, 30);
        var edgeId = new BrepEdgeId(Array.FindIndex(source.Edges.ToArray(), edge =>
            edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(new(10, 10, 30)).Length < Tolerance));
        var edge = source.GetEdge(edgeId);
        if (reverse != (source.GetVertex(edge.StartVertex!.Value).Point.Y > 10))
            source = ReverseSourceLine(source, edgeId);
        var peak = representation is "stations" or "linear-spline" or "quadratic-peak";
        double[] radii = reverse ? [0, 3, 4, 0] : [0, 4, 3, 0];
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        double[] weights = representation == "rational-spline" ? (reverse ? [1, 1.06, .94, 1] : [1, .94, 1.06, 1]) : [];
        RadiusLawStation[] peakStations = [new(0, 0), new(.5, 4), new(1, 0)];
        double[] peakControls = [2.6, 2.6];
        Brep? rounded;
        var success = representation switch
        {
            "bezier" => ExactRoundBuilder.TryRoundEdge(source, edgeId, new CubicRadiusLaw(0, radii[1], radii[2], 0), out rounded, Tolerance),
            "cubic-spline" => ExactRoundBuilder.TryRoundEdgeWithSplineRadius(source, edgeId, new(radii, knots), out rounded, Tolerance),
            "general-spline" or "rational-spline" =>
                ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(source, edgeId, new(3, radii, knots, weights), out rounded, Tolerance),
            "stations" => ExactRoundBuilder.TryRoundEdgeWithRadiusStations(source, edgeId, peakStations, out rounded, Tolerance),
            "linear-spline" => ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(source, edgeId, new(1, [0, 4, 0], [0, 0, .5, 1, 1]), out rounded, Tolerance),
            "quadratic-peak" => ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(source, edgeId,
                new(2, [0, peakControls[0], 4, peakControls[1], 0], [0, 0, 0, .5, .5, 1, 1, 1]), out rounded, Tolerance),
            _ => throw new ArgumentOutOfRangeException(nameof(representation)),
        };
        await Assert.That(success).IsTrue();
        var body = rounded!;
        var native = await SolidCoreReference.ReadObservations("spline_taper", "TEDTOOLKIT_SPLINE_TAPER_SOLIDCORE_REFERENCE");
        var name = representation switch
        {
            "rational-spline" => "double-tip-rational",
            "quadratic-peak" => "double-tip-quadratic-peak",
            _ => peak ? "double-tip-peak" : "double-tip-cubic",
        };
        var expected = native[name];
        var record = await CheckAgainst(body, expected, native[$"{name}-vertices"]);
        await CheckTwoTips(body, peak);
        var measures = BrepOperations.Measure(record, 1e-8);
        await Close(measures.SurfaceArea, expected[4], .003);
        await Close(measures.Volume, expected[5], .003);
        var removed = representation switch
        {
            "quadratic-peak" => RadiusLawCornerTests.IntegrateBallsUnion(20, peakStations, peakControls),
            _ => peak ? 2 * ZeroRadiusRoundTests.RemovedVolume(10, 4) : IntegrateExactTaper(radii, knots, weights, 20),
        };
        await Close(6000 - measures.Volume, removed, .0004);
        await CheckMesh(record, native[$"{name}-mesh"], .4);

        var exchange = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: Tolerance)]);
        var restored = ReadSolid(StepPart21.Parse(exchange.Text));
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(rebuilt.IsManifoldSolid).IsTrue();
        await CheckTwoTips(rebuilt, peak);
        await Close(BrepOperations.Measure(restored, 1e-8).Volume, measures.Volume, .0001);
    }

    [Test]
    [Arguments("wedge-default", false)]
    [Arguments("wedge-all", true)]
    [Arguments("wedge-rational", false)]
    [Arguments("wedge-rational", true)]
    public async Task Should_close_the_spline_taper_at_the_wedge_tip(string name, bool reverse)
    {
        var source = await ReadSource();
        var id = PickEdge(source);
        await Assert.That(id.Index).IsGreaterThanOrEqualTo(0);
        var backwards = source.GetVertex(source.GetEdge(id).StartVertex!.Value).Point.X > Length / 2;
        if (reverse != backwards)
            source = ReverseSourceLine(source, id);
        var (radii, knots) = TaperControls();
        var orientedRadii = reverse ? radii.Reverse().ToArray() : radii;
        double[] weights = name == "wedge-rational" ? [1, 1, .99, 1.01, .97, 1.03, .97, 1.01, .99, 1, 1] : [];
        var tip = new Point3d(40, 0, 15);
        Brep? rounded;
        if (weights.Length == 0)
        {
            var law = new CubicBSplineRadiusLaw(orientedRadii, knots);
            await Close(law.EvaluateWithDerivative(reverse ? 0 : 1).Radius, 0, 0);
            await Close(law.EvaluateWithDerivative(reverse ? 1 : 0).Radius, 13.5, 1e-12);
            await Assert.That(ExactRoundBuilder.TryRoundEdgeWithSplineRadius(source, id, law, out rounded, Tolerance)).IsTrue();
        }
        else
        {
            var law = new SplineRadiusLaw(3, orientedRadii, knots, weights);
            await Close(law.EvaluateWithDerivative(reverse ? 0 : 1).Radius, 0, 0);
            await Close(law.EvaluateWithDerivative(reverse ? 1 : 0).Radius, 13.5, 1e-12);
            await Assert.That(ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(source, id, law, out rounded, Tolerance)).IsTrue();
        }

        var body = rounded!;
        var native = await SolidCoreReference.ReadObservations("spline_taper", "TEDTOOLKIT_SPLINE_TAPER_SOLIDCORE_REFERENCE");
        var sourceRecord = await CheckAgainst(source, native[$"{name}-source"], native[$"{name}-source-vertices"]);
        await Close(BrepOperations.Measure(sourceRecord, 1e-8).Volume, 42000, 1e-8);
        await CheckMesh(sourceRecord, native[$"{name}-source-mesh"], .001);
        var expected = native[name];
        var record = await CheckAgainst(body, expected, native[$"{name}-vertices"]);
        await CheckTipAndRails(body, tip);
        var measures = BrepOperations.Measure(record, 1e-8);
        await Close(measures.SurfaceArea, expected[4], .003);
        await Close(measures.Volume, expected[5], .003);
        await Close(42000 - measures.Volume, IntegrateExactTaper(radii, knots, weights), .0004);
        await CheckMesh(record, native[$"{name}-mesh"], 2);

        var exchange = StepPartWriter.Write([new(record, DistanceUncertaintyMillimeters: Tolerance)]);
        var restored = ReadSolid(StepPart21.Parse(exchange.Text));
        restored.ValidateTopology(requireMatchingTrimParameters: true);
        var rebuilt = BrepConverter.ToKernel(restored, validateTopology: true);
        await Assert.That(rebuilt.IsManifoldSolid).IsTrue();
        await CheckTipAndRails(rebuilt, tip);
        await Close(BrepOperations.Measure(restored, 1e-8).Volume, measures.Volume, .0001);
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reject_a_taper_with_a_contact_rail_outside_the_wedge(bool bothTips)
    {
        var source = await ReadSource();
        var id = PickEdge(source);
        var (radii, knots) = TaperControls();
        if (bothTips)
            radii[0] = 0;
        radii[5] *= 3;
        if (source.GetVertex(source.GetEdge(id).StartVertex!.Value).Point.X > Length / 2)
            Array.Reverse(radii);
        var law = new CubicBSplineRadiusLaw(radii, knots);
        await Assert.That(ExactRoundBuilder.TryRoundEdgeWithSplineRadius(source, id, law, out var rounded)).IsFalse();
        await Assert.That(rounded).IsNull();
    }

    [Test]
    [Arguments(false, false)]
    [Arguments(true, false)]
    [Arguments(true, true)]
    public async Task Should_clip_the_wide_end_of_a_cubic_taper_with_nonzero_slope(bool rational, bool oblique)
    {
        Point3d[] corners = [new(0, 0, 0), new(12, 0, 0), new(7, 7, 0)];
        var source = oblique ? BrepPrimitives.CreateLinearSweep(
            [new LineSegment3d(corners[0], corners[1]).ToBSplineCurve(), new LineSegment3d(corners[1], corners[2]).ToBSplineCurve(),
                new LineSegment3d(corners[2], corners[0]).ToBSplineCurve()], new(0, 0, 1), 20) :
            BrepPrimitives.CreateBox(Frame3d.Identity, 14, 12, 20);
        var id = new BrepEdgeId(Array.FindIndex(source.Edges.ToArray(), edge =>
            edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(new(0, 0, 10)).Length < Tolerance));
        var start = source.GetVertex(source.GetEdge(id).StartVertex!.Value).Point;
        Brep? rounded;
        if (rational)
        {
            double[] radii = oblique ? [2.6, 3, 1, 0] : [4, 5, 1, 0];
            if (start.Z != 0)
                Array.Reverse(radii);
            var law = new SplineRadiusLaw(3, radii, [0, 0, 0, 0, 1, 1, 1, 1], [1, 1.04, 1.04, 1]);
            await Assert.That(ExactRoundBuilder.TryRoundEdgeWithRadiusLaw(source, id, law, out rounded, Tolerance)).IsTrue();
        }
        else
        {
            var law = start.Z == 0 ? new CubicRadiusLaw(4, 5, 1, 0) : new(0, 1, 5, 4);
            await Assert.That(ExactRoundBuilder.TryRoundEdge(source, id, law, out rounded, Tolerance)).IsTrue();
        }
        var body = rounded!;
        await Assert.That((body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.IsManifoldSolid))
            .IsEqualTo((source.Vertices.Length + 1, source.Edges.Length + 2, source.Faces.Length + 1, true));
        var wall = body.Faces.ToArray().Single(face => face.Surface.DegreeV > 2);
        var loop = body.GetLoop(wall.Loops[0]);
        var wide = body.GetEdge(loop.Edges[0].Edge);
        for (var i = 0; i <= 8; i++)
        {
            var parameter = wide.Interval.Evaluate(i / 8d);
            var foot = wide.Curve.Evaluate(parameter);
            var uv = loop.Edges[0].ParameterCurve.Evaluate(parameter);
            await Close(foot.Z, 0, Tolerance);
            await Close(foot.OffsetFrom(wall.Surface.Evaluate(uv.X, uv.Y)).Length, 0, Tolerance);
        }
        BrepConverter.ToRecord(body).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_make_a_cubic_envelope_sheet_with_one_tip_vertex()
    {
        var first = new RollingBallSupport(new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1)), 4);
        var second = new RollingBallSupport(new PlanarSurface3d(default, new(0, 0, 1), new(1, 0, 0)), 4);
        var tip = new Point3d(0, 0, 20);
        await Assert.That(ExactRoundBuilder.TryCreateCubicRadiusRound(first, second, default, tip, new(4, 4, 2, 0), out var fit)).IsTrue();
        var sheet = fit!.ToBrep();
        await Assert.That((sheet.Vertices.Length, sheet.Edges.Length, sheet.Faces.Length)).IsEqualTo((3, 3, 1));
        await Close(sheet.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(tip).Length), 0, 1e-10);
        BrepConverter.ToRecord(sheet).ValidateTopology(requireMatchingTrimParameters: true);
    }

    [Test]
    public async Task Should_make_a_rational_quartic_envelope_sheet_with_one_tip_vertex()
    {
        var first = new RollingBallSupport(new PlanarSurface3d(default, new(0, 1, 0), new(0, 0, 1)), 4);
        var second = new RollingBallSupport(new PlanarSurface3d(default, new(0, 0, 1), new(1, 0, 0)), 4);
        var law = new SplineRadiusLaw(4, [4, 4, 3, 1, 0], [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [1, .9, 1.1, .95, 1]);
        var tip = new Point3d(0, 0, 20);
        await Assert.That(ExactRoundBuilder.TryCreateRadiusLawRound(first, second, default, tip, law, out var fit)).IsTrue();
        var patch = fit!;
        await Assert.That(patch.EnvelopeErrorBound).IsLessThanOrEqualTo(Tolerance);
        foreach (var fraction in new[] { .07, .31, .66, .93 })
        {
            var (radius, derivative) = law.EvaluateWithDerivative(fraction);
            var slope = derivative / 20;
            var weight = Math.Sqrt(.5 / (1 + slope * slope));
            const double cross = .41;
            var a = (1 - cross) * (1 - cross);
            var b = 2 * cross * (1 - cross) * weight;
            var c = cross * cross;
            var sum = a + b + c;
            var expected = new Point3d(radius * c / sum, radius * a / sum, 20 * fraction + radius * slope * b / sum);
            await Close(patch.Surface.Evaluate(20 * fraction, cross).OffsetFrom(expected).Length, 0, patch.EnvelopeErrorBound);
        }
        var sheet = patch.ToBrep();
        await Assert.That((sheet.Vertices.Length, sheet.Edges.Length, sheet.Faces.Length)).IsEqualTo((3, 3, 1));
        await Close(sheet.Vertices.ToArray().Min(vertex => vertex.Point.OffsetFrom(tip).Length), 0, 0);
        BrepConverter.ToRecord(sheet).ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static async Task<Brep> ReadSource()
    {
        var path = Path.Combine(AppContext.BaseDirectory, "Reference", "wedge_taper_source.stp");
        var record = ReadSolid(StepPart21.Parse(await File.ReadAllTextAsync(path)));
        return BrepConverter.ToKernel(record, validateTopology: true);
    }

    private static BrepRecord ReadSolid(StepExchange part)
    {
        var representation = part.Entities.Values.Single(entity => entity.Name == "ADVANCED_BREP_SHAPE_REPRESENTATION");
        var context = ((StepParameter.Reference)representation.Parameters[2]).Id;
        var id = part.Entities.Values.Single(entity => entity.Name == "MANIFOLD_SOLID_BREP").Id;
        return new StepGeometryReader(part, context).ReadSolid(id);
    }

    private static BrepEdgeId PickEdge(Brep body)
    {
        var middle = new Point3d(20, 0, 15);
        return new(Array.FindIndex(body.Edges.ToArray(), edge =>
            edge.Curve.Evaluate(edge.Interval.Evaluate(.5)).OffsetFrom(middle).Length < Tolerance));
    }

    private static Brep ReverseSourceLine(Brep body, BrepEdgeId id)
    {
        var edges = body.Edges.ToArray();
        var edge = edges[id.Index];
        var start = edge.EndVertex!.Value;
        var end = edge.StartVertex!.Value;
        edges[id.Index] = edge with { StartVertex = start, EndVertex = end, Interval = new(0, 1),
            Curve = new LineSegment3d(body.GetVertex(start).Point, body.GetVertex(end).Point), CurveLabel = null };
        var loops = Array.ConvertAll(body.Loops.ToArray(), loop => new BrepLoop(Array.ConvertAll(loop.Edges.ToArray(), use =>
            use.Edge != id ? use : use with
            {
                IsReversed = !use.IsReversed,
                ParameterCurve = new LineSegment3d(use.ParameterCurve.Evaluate(use.ParameterCurve.DomainEnd),
                    use.ParameterCurve.Evaluate(use.ParameterCurve.DomainStart))
            })));
        return new(body.Vertices.ToArray(), edges, loops, body.Faces.ToArray(), body.Shells.ToArray(), body.Regions.ToArray());
    }

    private static (double[] Radii, double[] Knots) TaperControls()
    {
        double[] knots = [0, 0, 0, 0, .125, .25, .375, .5, .625, .75, .875, 1, 1, 1, 1];
        var radii = new double[knots.Length - 4];
        for (var i = 0; i < radii.Length; i++)
        {
            var fraction = (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3;
            radii[i] = .9 * Math.Min(15, 20 * (1 - fraction));
        }
        return (radii, knots);
    }

    private static async Task<BrepRecord> CheckAgainst(Brep body, double[] expected, double[] coordinates)
    {
        await Assert.That(body.IsManifoldSolid).IsTrue();
        double[] counts = [body.Vertices.Length, body.Edges.Length, body.Faces.Length, body.Regions.Length];
        await Assert.That(counts.SequenceEqual(expected[..4])).IsTrue();
        var vertices = body.Vertices.ToArray();
        foreach (var p in coordinates.Chunk(3))
        {
            var point = new Point3d(p[0], p[1], p[2]);
            await Close(vertices.Min(vertex => vertex.Point.OffsetFrom(point).Length), 0, Tolerance);
        }
        var record = BrepConverter.ToRecord(body);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        return record;
    }

    private static async Task CheckTipAndRails(Brep body, Point3d tip)
    {
        var faces = body.Faces.ToArray();
        var round = faces.Single(face => face.Loops.ToArray().Any(id => body.GetLoop(id).TrimCount > body.GetLoop(id).Edges.Length));
        var loop = body.GetLoop(round.Loops[0]);
        var pole = Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Single(trim => trim.SingularVertex.HasValue);
        var vertex = pole.SingularVertex!.Value;
        await Close(body.GetVertex(vertex).Point.OffsetFrom(tip).Length, 0, Tolerance);
        var rails = loop.Edges.ToArray().Where(use =>
        {
            var edge = body.GetEdge(use.Edge);
            return edge.StartVertex == vertex || edge.EndVertex == vertex;
        }).ToArray();
        await Assert.That(rails.Length).IsEqualTo(2);
        foreach (var fraction in new[] { .13, .47, .81 })
        {
            var pv = body.EvaluateParameterTrim(pole, fraction);
            await Close(round.Surface.Evaluate(pv.X, pv.Y).OffsetFrom(tip).Length, 0, Tolerance);
            foreach (var use in rails)
            {
                var mate = faces.Single(face => face != round && body.GetLoop(face.Loops[0]).Edges.ToArray().Any(used => used.Edge == use.Edge));
                var edge = body.GetEdge(use.Edge);
                var t = edge.Interval.Evaluate(fraction);
                var uv = use.ParameterCurve.Evaluate(t);
                var spatial = edge.Curve.Evaluate(t);
                await Close(round.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(spatial).Length, 0, Tolerance);
                await Assert.That(mate.Plane).IsNotNull();
                var trim = body.GetLoop(mate.Loops[0]).Edges.ToArray().Single(item => item.Edge == use.Edge);
                var local = trim.ParameterCurve.Evaluate(new ParameterInterval(trim.ParameterCurve.DomainStart,
                    trim.ParameterCurve.DomainEnd).Evaluate(fraction));
                var u = Math.Clamp(local.X, mate.Surface.DomainU.Start, mate.Surface.DomainU.End);
                var v = Math.Clamp(local.Y, mate.Surface.DomainV.Start, mate.Surface.DomainV.End);
                await Close(mate.Surface.Evaluate(u, v).OffsetFrom(spatial).Length, 0, Tolerance);
            }
        }
    }

    private static async Task CheckMesh(BrepRecord record, double[] native, double tolerance)
    {
        var mesh = BrepTessellator.Tessellate(record, new BrepTessellationOptions(.01) { RefineSurfaceInterior = true });
        var measured = HollowCylinderTests.MeasureMesh(mesh);
        await Assert.That((measured.OpenEdges, measured.InvalidEdges, measured.Euler)).IsEqualTo((0, 0, 2));
        await Assert.That(native[2..5].SequenceEqual([0d, 0d, 2d])).IsTrue();
        await Close(measured.Area, native[5], tolerance);
        await Close(measured.Volume, native[6], tolerance);
    }

    private static async Task CheckTwoTips(Brep body, bool peak)
    {
        var loops = body.Faces.ToArray().Select(face => (face.Surface, Loop: body.GetLoop(face.Loops[0])))
            .Where(face => face.Loop.TrimCount > face.Loop.Edges.Length).ToArray();
        await Assert.That(loops.Length).IsEqualTo(peak ? 2 : 1);
        var tips = new List<Point3d>();
        foreach (var (surface, loop) in loops)
        foreach (var trim in Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim))
        {
            if (trim.SingularVertex is not { } vertex)
                continue;
            var tip = body.GetVertex(vertex).Point;
            tips.Add(tip);
            foreach (var fraction in new[] { .13, .47, .81 })
            {
                var uv = body.EvaluateParameterTrim(trim, fraction);
                await Close(surface.Evaluate(uv.X, uv.Y).OffsetFrom(tip).Length, 0, Tolerance);
            }
            await Assert.That(loop.Edges.ToArray().Count(use =>
            {
                var edge = body.GetEdge(use.Edge);
                return edge.StartVertex == vertex || edge.EndVertex == vertex;
            })).IsEqualTo(2);
        }
        await Assert.That(tips.Count).IsEqualTo(2);
        var sorted = tips.OrderBy(point => point.Y).ToArray();
        await Close(sorted[0].OffsetFrom(new(10, 0, 30)).Length, 0, Tolerance);
        await Close(sorted[1].OffsetFrom(new(10, 20, 30)).Length, 0, Tolerance);

        if (!peak)
            return;
        var id = loops[0].Loop.Edges.ToArray().Select(use => use.Edge)
            .Intersect(loops[1].Loop.Edges.ToArray().Select(use => use.Edge)).Single();
        var shared = body.GetEdge(id);
        foreach (var fraction in new[] { 0d, .23, .63, 1d })
        {
            var point = shared.Curve.Evaluate(shared.Interval.Evaluate(fraction));
            await Close(point.Y, 10, Tolerance);
            foreach (var (surface, loop) in loops)
            {
                var trim = loop.Edges.ToArray().Single(use => use.Edge == id).ParameterCurve;
                var uv = trim.Evaluate(new ParameterInterval(trim.DomainStart, trim.DomainEnd).Evaluate(fraction));
                await Close(surface.Evaluate(uv.X, uv.Y).OffsetFrom(point).Length, 0, Tolerance);
            }
        }
    }

    private static double IntegrateExactTaper(double[] radii, double[] knots, double[] weights, double length = Length)
    {
        // The only flux of (0, y/2, z/2) is through the envelope. Integrate
        // the exact rational touch section before fitting any spatial spline.
        var radiusLaw = new BSplineCurve(3, Array.ConvertAll(radii, r => new Point3d(r, 0, 0)), knots, weights);
        var volume = 0d;
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        var breaks = knots.Distinct().ToArray();
        for (var i = 1; i < breaks.Length; i++)
        foreach (var along in GaussLegendreRule.GetNodes(16))
        {
            var s = along.MapTo(breaks[i - 1], breaks[i]);
            var r = radiusLaw.EvaluateDerivatives(s.Location, derivatives).X;
            var slope = derivatives[0].X / length;
            var acceleration = derivatives[1].X / (length * length);
            var q = 1 + slope * slope;
            var weight = Math.Sqrt(.5 / q);
            var weightRate = -weight * slope * acceleration / q;
            foreach (var across in GaussLegendreRule.GetNodes(24))
            {
                var v = across.MapTo(0, 1);
                var t = v.Location;
                var a = (1 - t) * (1 - t);
                var b = 2 * t * (1 - t) * weight;
                var c = t * t;
                var w = a + b + c;
                var ds = 2 * t * (1 - t) * weightRate;
                var at = -2 * (1 - t);
                var bt = 2 * (1 - 2 * t) * weight;
                var ct = 2 * t;
                var dt = at + bt + ct;
                var y = r * a / w;
                var z = r * c / w;
                var du = new Vector3d(1 + (slope * slope + r * acceleration) * b / w + r * slope * ds * (a + c) / (w * w),
                    slope * a / w - y * ds / w, slope * c / w - z * ds / w);
                var dv = new Vector3d(r * slope * (bt - b * dt / w) / w, (r * at - y * dt) / w, (r * ct - z * dt) / w);
                volume -= new Vector3d(0, y / 2, z / 2).Dot(du.Cross(dv)) * length * s.Weight * v.Weight;
            }
        }
        return volume;
    }

    private static async Task Close(double value, double expected, double tolerance) =>
        await Assert.That(Math.Abs(value - expected)).IsLessThanOrEqualTo(tolerance);
}
