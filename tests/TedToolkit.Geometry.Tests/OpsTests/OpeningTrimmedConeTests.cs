using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class OpeningTrimmedConeTests
{
    private static readonly Frame3d Frame = Frame3d.Identity.Translate(new(2, -3, 4));
    private static readonly BrepFaceId Wall = new(0);

    [Test]
    [Arguments("lower-open", false, false, false, .5d)]
    [Arguments("upper-open", true, false, false, .5d)]
    [Arguments("lower-open-swapped", false, true, false, .5d)]
    [Arguments("lower-inset", false, false, false, -.4d)]
    [Arguments("periodic-open", false, false, true, .5d)]
    public async Task Should_rebuild_the_boundary_of_an_offset_cone_with_an_authored_pole(
        string key, bool upper, bool swapped, bool periodic, double distance)
    {
        var source = CreateSheet(upper, periodic);
        if (swapped)
            source = BrepStitcher.FlipFaces(source, [Wall]);
        var sourceFace = source.GetFace(Wall);
        var sourceLoop = source.GetLoop(sourceFace.Loops[0]);
        var oldTrims = Enumerable.Range(0, sourceLoop.TrimCount).Select(sourceLoop.GetTrim).ToArray();
        var signedDistance = swapped ? -distance : distance;
        var result = BrepOperations.OffsetSurfaces(BrepConverter.ToRecord(source), [Wall], signedDistance, .001);
        var portable = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(result.Body))!;
        portable.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(portable);

        var reference = await SolidCoreReference.ReadObservations("opening_trimmed_cones",
            "TEDTOOLKIT_OPENING_TRIMMED_CONES_REFERENCE");
        var native = reference[key];
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(result.OpenEdges.Length).IsEqualTo((int)native[2]);
        await Assert.That(result.IsClosed).IsEqualTo(native[3] != 0);
        await Assert.That(body.Faces.ToArray().Sum(face => face.Loops.Length)).IsEqualTo((int)native[4]);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[5]).Within(2e-5);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[6]);
        var vertices = body.Vertices.ToArray();
        for (var i = 7; i < native.Length; i += 3)
        {
            var expected = new Point3d(native[i], native[i + 1], native[i + 2]);
            await Assert.That(vertices.Min(vertex => vertex.Point.OffsetFrom(expected).Length)).IsLessThan(1e-6);
        }

        var wall = body.GetFace(Wall);
        var loop = body.GetLoop(wall.Loops[0]);
        var meridian = swapped ? sourceFace.Surface.ActiveSurfaceBounds.U : sourceFace.Surface.ActiveSurfaceBounds.V;
        BrepEdgeId? openedRim = null;
        var singularCount = 0;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            var trim = loop.GetTrim(i);
            if (trim.Edge is not { } id)
            {
                singularCount++;
                var uv = trim.ParameterCurve.Evaluate(.5);
                await Assert.That(wall.Surface.Evaluate(uv.X, uv.Y).OffsetFrom(body.GetVertex(trim.SingularVertex!.Value).Point).Length)
                    .IsLessThan(1e-10);
                continue;
            }

            var edge = body.GetEdge(id);
            var t = edge.Interval.Midpoint;
            var target = trim.ParameterCurve.Evaluate(t);
            var old = oldTrims.Where(candidate => candidate.ParameterCurve.DomainStart <= edge.Interval.Min &&
                edge.Interval.Max <= candidate.ParameterCurve.DomainEnd).MinBy(candidate => candidate.ParameterCurve.Evaluate(t)
                .OffsetFrom(target).Length);
            if (old.SingularVertex.HasValue)
            {
                openedRim = id;
                await Assert.That(edge.StartVertex == edge.EndVertex).IsEqualTo(periodic);
                await Assert.That(((BSplineCurve)edge.Curve).TryReadOffsetCircle(1e-9, out var circle, out _)).IsTrue();
                await Assert.That(circle.Radius).IsEqualTo(distance * 3 / Math.Sqrt(13)).Within(1e-10);
            }
            foreach (var fraction in new[] { 0d, .19d, .47d, .83d, 1d })
            {
                var parameter = edge.Interval.Evaluate(fraction);
                var uv = trim.ParameterCurve.Evaluate(parameter);
                await Assert.That(uv.OffsetFrom(old.ParameterCurve.Evaluate(parameter)).Length).IsLessThan(1e-10);
                var point = sourceFace.Surface.Evaluate(uv.X, uv.Y);
                var (_, du, dv) = sourceFace.Surface.EvaluateWithDerivatives(
                    swapped ? meridian.Midpoint : uv.X, swapped ? uv.Y : meridian.Midpoint);
                if (!du.Cross(dv).TryUnitize(out var normal))
                    throw new InvalidOperationException("The cone's regular meridian has no normal.");
                var spatial = edge.Curve.Evaluate(parameter);
                await Assert.That(spatial.OffsetFrom(point.Along(normal, signedDistance)).Length).IsLessThan(1e-9);
                await Assert.That(spatial.OffsetFrom(wall.Surface.Evaluate(uv.X, uv.Y)).Length).IsLessThan(1e-9);
            }
        }
        await Assert.That(singularCount).IsEqualTo(distance < 0 ? 1 : 0);
        await Assert.That(openedRim.HasValue).IsEqualTo(distance > 0);
        if (periodic)
        {
            var cap = body.GetFace(new(1));
            var sphere = (SphereFaceLabel)cap.SurfaceLabel!;
            await Assert.That(sphere.Frame.Origin.OffsetFrom(Frame.Origin).Length).IsLessThan(1e-12);
            await Assert.That(sphere.Radius).IsEqualTo(distance);
            await Assert.That(body.GetRadialEdgeUses(openedRim!.Value).Length).IsEqualTo(2);
        }
    }

    private static Brep CreateSheet(bool upper, bool periodic)
    {
        var (startRadius, endRadius) = upper ? (2d, 0d) : (0d, 2d);
        var surface = SurfaceOfRevolution3d.CreateCone(Frame, startRadius, endRadius, 3).ToBSplineSurface();
        var (a, b, c, d, middle) = periodic
            ? (new Point2d(0, 0), new Point2d(1, 0), new Point2d(1, .62), new Point2d(0, .62), new Point2d(.52, .85))
            : (new Point2d(.12, 0), new Point2d(.66, 0), new Point2d(.72, .59), new Point2d(.28, .8), new Point2d(.49, .81));
        Point2d[][] paths = [[a, b], [b, c], [c, middle, d], [d, a]];
        if (upper)
            Array.Reverse(paths);
        var vertices = new List<BrepVertex>();
        var edges = new List<BrepEdge>();
        var trims = new BrepTrim[paths.Length];
        for (var i = 0; i < trims.Length; i++)
        {
            var path = paths[i];
            if (upper)
                Array.Reverse(path);
            var periodicSeam = periodic && i == 3;
            if (periodicSeam)
                Array.Reverse(path);
            var points = Array.ConvertAll(path, point => new Point3d(point.X, 3 * (upper ? 1 - point.Y : point.Y), 0));
            var interval = periodicSeam ? edges[0].Interval : new ParameterInterval(5 + 3 * i, 7 + 3 * i);
            var parameters = (points.Length == 2 ? new LineSegment3d(points[0], points[1]).ToBSplineCurve() :
                new BSplineCurve(2, points, [0, 0, 0, 1, 1, 1], [1, .85, 1])).Reparameterize(interval);
            var start = Vertex(points[0]);
            var end = Vertex(points[^1]);
            if (i == (upper ? 3 : 0))
                trims[i] = new(null, start, false, parameters);
            else if (periodicSeam)
                trims[i] = new(new(0), null, true, parameters);
            else
            {
                var trace = new CurveOnSurface(surface, parameters);
                var fitted = trace.ApproximateAsSpline(1e-8, options: new(MatchParameterization: true, RecognizeCircularArcs: false));
                trims[i] = new(new(edges.Count), null, false, parameters);
                edges.Add(new(fitted.Curve, interval, start, end) { Tolerance = fitted.MaximumSampledDeviation });
            }
        }
        var label = new ConeFaceLabel(Frame, startRadius, Math.Atan2(endRadius - startRadius, 3));
        return new([.. vertices], [.. edges], [new(trims)], [new(surface, [new(0)], false, surfaceLabel: label)],
            [new(new(0), [new(Wall, false), new(Wall, true)])], [new(true, [new(0)])]);

        BrepVertexId Vertex(Point3d uv)
        {
            var point = surface.Evaluate(uv.X, uv.Y);
            var id = vertices.FindIndex(vertex => vertex.Point.OffsetFrom(point).Length < 1e-12);
            if (id < 0)
            {
                id = vertices.Count;
                vertices.Add(new(point));
            }
            return new(id);
        }
    }
}
