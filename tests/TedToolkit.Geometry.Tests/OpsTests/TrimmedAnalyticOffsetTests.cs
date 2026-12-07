using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class TrimmedAnalyticOffsetTests
{
    private static readonly Frame3d Placement = Frame3d.Identity.Translate(new(2, -3, 4));
    private static readonly BrepFaceId Face = new(0);

    [Test]
    [Arguments("cone-triangle", false, false, .5d)]
    [Arguments("cone-triangle-shrink", false, false, -2.6d)]
    [Arguments("torus-hole", true, false, .5d)]
    [Arguments("torus-hole-swapped", true, true, -.5d)]
    public async Task Should_lift_nonisoparametric_trims_on_exact_offsets(string key, bool toroidal, bool swapped, double distance)
    {
        var source = CreateSheet(toroidal);
        if (swapped)
            source = BrepStitcher.FlipFaces(source, [Face]);
        var record = BrepConverter.ToRecord(source);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var result = BrepOperations.OffsetSurfaces(record, [Face], distance, .001);
        var roundTrip = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        roundTrip.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(roundTrip);
        var resultFace = body.GetFace(Face);
        var sourceFace = source.GetFace(Face);
        var native = (await ReadReference())[key];
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.OpenEdges.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.IsClosed).IsEqualTo(native[3] != 0);
        await Assert.That(resultFace.Loops.Length).IsEqualTo((int)native[4]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[5]).Within(2e-5);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[6]);
        var sourceBounds = sourceFace.Surface.ActiveSurfaceBounds;
        if (distance == -2.6)
        {
            var expectedApex = (2.6 * 3 / Math.Sqrt(13) - 2) * 1.5;
            await Assert.That(resultFace.Surface.ActiveSurfaceBounds.Min.Y).IsEqualTo(expectedApex).Within(1e-10);
            await Assert.That(resultFace.Surface.ActiveSurfaceBounds.Max).IsEqualTo(sourceBounds.Max);
        }
        else
            await Assert.That(resultFace.Surface.ActiveSurfaceBounds).IsEqualTo(sourceBounds);
        await Assert.That(resultFace.SurfaceLabel is TorusFaceLabel).IsEqualTo(toroidal);
        var points = body.Vertices.ToArray();
        for (var i = 7; i < native.Length; i += 3)
        {
            var expected = new Point3d(native[i], native[i + 1], native[i + 2]);
            await Assert.That(points.Min(vertex => vertex.Point.OffsetFrom(expected).Length)).IsLessThan(1e-6);
        }

        foreach (var sourceLoopId in sourceFace.Loops.ToArray())
        {
            var sourceLoop = source.GetLoop(sourceLoopId);
            foreach (var original in sourceLoop.Edges.ToArray())
            {
                var interval = source.GetEdge(original.Edge).Interval;
                var trims = resultFace.Loops.ToArray().SelectMany(loop => body.GetLoop(loop).Edges.ToArray());
                var trim = trims.Single(use => body.GetEdge(use.Edge).Interval == interval);
                var edge = body.GetEdge(trim.Edge);
                var spline = (BSplineCurve)edge.Curve;
                foreach (var knot in spline.Knots.ToArray().Distinct().Where(knot => interval.Min < knot && knot < interval.Max))
                    await Assert.That(spline.Evaluate(knot, SplineKnotSide.Left).OffsetFrom(spline.Evaluate(knot)).Length).IsLessThan(1e-8);
                for (var i = 0; i <= 20; i++)
                {
                    var parameter = interval.Evaluate(i / 20d);
                    var uv = original.ParameterCurve.Evaluate(parameter);
                    var actualUv = trim.ParameterCurve.Evaluate(parameter);
                    await Assert.That(actualUv.OffsetFrom(uv).Length).IsLessThan(2e-12);
                    var (point, du, dv) = sourceFace.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
                    if (!du.Cross(dv).TryUnitize(out var normal))
                        throw new InvalidOperationException("The source fixture has a singular trim.");
                    await Assert.That(edge.Curve.Evaluate(parameter).OffsetFrom(point.Along(normal, distance)).Length)
                        .IsLessThan(1e-8);
                }
            }
        }
    }

    [Test]
    [Arguments("oblique", 1.2d, false, false, 1)]
    [Arguments("oblique-swapped", 1.2d, false, true, 1)]
    [Arguments("twice-on-one-trim", .54d, false, false, 1)]
    [Arguments("opened-hole", 1.12d, true, false, 2)]
    [Arguments("enclosed-hole", .75d, true, false, 1)]
    [Arguments("upper", 1.8d, false, false, 1)]
    [Arguments("upper-swapped", 1.8d, false, true, 1)]
    [Arguments("split-lobes", 1.35d, false, false, 2)]
    public async Task Should_recut_conical_uv_loops_at_a_new_apex(string key, double cut, bool hole, bool swapped, int singularCount)
    {
        var narrowing = key.StartsWith("upper", StringComparison.Ordinal);
        var source = CreateSheet(toroidal: false, coneHole: hole, narrowing: narrowing, splitLobes: key == "split-lobes");
        if (swapped)
            source = BrepStitcher.FlipFaces(source, [Face]);
        var sourceFace = source.GetFace(Face);
        var originalTrims = sourceFace.Loops.ToArray().SelectMany(loop => source.GetLoop(loop).Edges.ToArray()).ToArray();
        var availableRadius = narrowing ? 4 - cut * (2d / 3) : 2 + cut * (2d / 3);
        var magnitude = availableRadius * Math.Sqrt(13) / 3;
        var distance = swapped ? magnitude : -magnitude;
        var operand = BrepConverter.ToRecord(source);
        var captured = BrepOperations.OffsetSurfacesWithHistory(operand, [Face], distance, .001);
        var result = captured.Sewn;
        var record = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record);
        var faces = body.Faces.ToArray();
        captured.History.ValidateCounts(new(record.Faces.Length, record.Edges.Length), [new(operand.Faces.Length, operand.Edges.Length)]);
        await Assert.That(captured.History.Faces.All(face => face.Origins.SequenceEqual([BrepHistoryFaceOrigin.Offset(0, 0)]))).IsTrue();
        var native = (await SolidCoreReference.ReadObservations("conical_apex_trim", "TEDTOOLKIT_CONICAL_APEX_TRIM_REFERENCE"))[key];
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.OpenEdges.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.IsClosed).IsEqualTo(native[3] != 0);
        await Assert.That(faces.Sum(face => face.Loops.Length)).IsEqualTo((int)native[4]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[5]).Within(2e-5);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[6]);
        var vertices = body.Vertices.ToArray();
        for (var i = 7; i < native.Length; i += 3)
        {
            var expected = new Point3d(native[i], native[i + 1], native[i + 2]);
            await Assert.That(vertices.Min(vertex => vertex.Point.OffsetFrom(expected).Length)).IsLessThan(1e-6);
        }
        var pole = Placement.Origin.Along(Placement.ZAxis, cut + (narrowing ? -1 : 1) * magnitude * 2 / Math.Sqrt(13));
        var poles = new List<BrepVertexId>();
        var fromFirstEdge = 0;
        foreach (var face in faces)
        {
            var bounds = face.Surface.ActiveSurfaceBounds;
            var meridian = swapped ? bounds.U : bounds.V;
            await Assert.That(narrowing ? meridian.Max : meridian.Min).IsEqualTo(cut).Within(1e-11);
            foreach (var loopId in face.Loops.ToArray())
            {
                var loop = body.GetLoop(loopId);
                for (var i = 0; i < loop.TrimCount; i++)
                {
                    var trim = loop.GetTrim(i);
                    if (trim.SingularVertex is { } apex)
                    {
                        poles.Add(apex);
                        var pcurve = trim.ParameterCurve;
                        await Assert.That(body.GetVertex(apex).Point.OffsetFrom(pole).Length).IsLessThan(1e-10);
                        foreach (var fraction in new[] { 0d, .37d, 1d })
                        {
                            var uv = pcurve.Evaluate(double.Lerp(pcurve.DomainStart, pcurve.DomainEnd, fraction));
                            await Assert.That(face.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(pole).Length).IsLessThan(1e-10);
                        }
                        continue;
                    }

                    var edge = body.GetEdge(trim.Edge!.Value);
                    var old = originalTrims.Single(use =>
                    {
                        var range = source.GetEdge(use.Edge).Interval;
                        return range.Contains(edge.Interval.Min) && range.Contains(edge.Interval.Max);
                    });
                    await Assert.That(captured.History.Edges[trim.Edge!.Value.Index].Origins.Single())
                        .IsEqualTo(new BrepHistoryEdgeOrigin.Edge(0, old.Edge.Index));
                    if (old.Edge.Index == 0)
                        fromFirstEdge++;
                    foreach (var fraction in new[] { 0d, .17d, .55d, 1d })
                    {
                        var parameter = edge.Interval.Evaluate(fraction);
                        var uv = old.ParameterCurve.Evaluate(parameter);
                        await Assert.That(trim.ParameterCurve.Evaluate(parameter).OffsetFrom(uv).Length).IsLessThan(2e-10);
                        var (point, du, dv) = sourceFace.Surface.EvaluateWithDerivatives(uv.X, uv.Y);
                        if (!du.Cross(dv).TryUnitize(out var normal))
                            throw new InvalidOperationException("The regular source trim has a singular normal.");
                        await Assert.That(edge.Curve.Evaluate(parameter).OffsetFrom(point.Along(normal, distance)).Length).IsLessThan(1e-9);
                    }
                }
            }
        }
        await Assert.That(poles.Count).IsEqualTo(singularCount);
        await Assert.That(poles.Distinct().Count()).IsEqualTo(1);
        await Assert.That(fromFirstEdge).IsEqualTo(narrowing ? 1 : key == "twice-on-one-trim" ? 2 : 0);
    }

    internal static Brep CreateSheet(bool toroidal, bool coneHole = false, bool narrowing = false, bool splitLobes = false)
    {
        var (baseRadius, topRadius) = narrowing ? (4d, 2d) : (2d, 4d);
        var surface = toroidal ? SurfaceOfRevolution3d.CreateTorus(Placement, 6, 2).ToBSplineSurface() :
            SurfaceOfRevolution3d.CreateCone(Placement, baseRadius, topRadius, 3).ToBSplineSurface();
        IBrepFaceLabel label = toroidal ? new TorusFaceLabel(Placement, 6, 2, 0) :
            new ConeFaceLabel(Placement, baseRadius, Math.Atan2(topRadius - baseRadius, 3));
        return CreateTrimmedSheet(surface, toroidal || coneHole, splitLobes, label);
    }

    internal static Brep CreateTrimmedSheet(BSplineSurface surface, bool hole, bool splitLobes = false, IBrepFaceLabel? label = null)
    {
        var bounds = surface.ActiveSurfaceBounds;
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var loops = new List<BrepLoop>();
        if (splitLobes)
            AddLoop([new(.14, .16), new(.72, .16), new(.72, .73), new(.57, .73),
                new(.57, .32), new(.29, .32), new(.29, .73), new(.14, .73)], curved: false);
        else
            AddLoop([new(.12, .19), new(.68, .22), new(.47, .72)], curved: true);
        if (hole)
            AddLoop([new(.42, .32), new(.44, .44), new(.54, .35)], curved: false);
        var ids = Enumerable.Range(0, loops.Count).Select(index => new BrepLoopId(index)).ToArray();
        return new([.. vertices], [.. edges], [.. loops], [new(surface, ids, false, surfaceLabel: label)],
            [new(new(0), [new(Face, false), new(Face, true)])], [new(true, [new(0)])]);

        void AddLoop(Point2d[] corners, bool curved)
        {
            var first = vertices.Count;
            foreach (var corner in corners)
            {
                var uv = Map(corner);
                vertices.Add(new(surface.Evaluate(uv.X, uv.Y)));
            }
            var trims = new BrepTrim[corners.Length];
            for (var i = 0; i < trims.Length; i++)
            {
                var next = (i + 1) % trims.Length;
                var reversed = i == 1;
                var start = Map(corners[reversed ? next : i]);
                var end = Map(corners[reversed ? i : next]);
                var id = edges.Count;
                var interval = new ParameterInterval(-9 + 3 * id, -7 + 3 * id);
                var uv = curved && i == 0
                    ? new BSplineCurve(2, [start, Map(new(.41, .11)), end], [0, 0, 0, 1, 1, 1], [1, .8, 1])
                    : new LineSegment3d(start, end).ToBSplineCurve();
                uv = uv.Reparameterize(interval);
                var trace = new CurveOnSurface(surface, uv);
                var fit = trace.ApproximateAsSpline(1e-8, options: new(MatchParameterization: true, RecognizeCircularArcs: false));
                var a = new BrepVertexId(first + (reversed ? next : i));
                var b = new BrepVertexId(first + (reversed ? i : next));
                edges.Add(new(fit.Curve, interval, a, b) { Tolerance = fit.MaximumSampledDeviation });
                trims[i] = new(new(id), null, reversed, uv);
            }
            loops.Add(new(trims));
        }

        Point3d Map(Point2d p) => new(bounds.U.Evaluate(p.X), bounds.V.Evaluate(p.Y), 0);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadReference() => SolidCoreReference.ReadObservations(
        "trimmed_analytic_offsets", "TEDTOOLKIT_TRIMMED_ANALYTIC_OFFSETS_REFERENCE");
}
