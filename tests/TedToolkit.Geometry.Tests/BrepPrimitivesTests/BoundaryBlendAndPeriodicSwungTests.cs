using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class BoundaryBlendAndPeriodicSwungTests
{
    /// <summary>Compares the blend surface added by the default and reversed end modes on the native box fixture.</summary>
    [Test]
    [Arguments("blend", false)]
    [Arguments("blend-opposite", true)]
    public async Task Should_append_the_native_blend_and_preserve_source_topology(string key, bool reverseEndTangent)
    {
        var native = (await Reference())[key];
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var record = BrepConverter.ToRecordWithRadialUses(source);
        var (firstFace, firstEdge) = LocateBoundary(source, native, 0);
        var (secondFace, secondEdge) = LocateBoundary(source, native, 9);
        var (result, blend) = BrepOperations.AddBoundaryBlend(record, firstFace, firstEdge, secondFace, secondEdge, reverseEndTangent);
        await Assert.That(native[18]).IsEqualTo(1);
        await Assert.That(blend.Index).IsEqualTo(record.Faces.Length);
        await Assert.That(result.Faces.Length).IsEqualTo((int)native[19]);
        await Assert.That(result.Vertices.Take(record.Vertices.Length).SequenceEqual(record.Vertices)).IsTrue();
        var body = await RoundTrip(result);
        for (var i = 0; i < source.Edges.Length; i++)
            await Assert.That(body.GetRadialEdgeUses(new(i)).SequenceEqual(source.GetRadialEdgeUses(new(i)))).IsTrue();
        await Assert.That(body.GetMaterialCensus().SolidCount).IsEqualTo(1);
        await Assert.That(body.GetVolume()).IsEqualTo(1).Within(1e-8);

        var surface = body.GetFace(blend).Surface;
        var index = 20;
        foreach (var v in new[] { 0d, .27, .75, 1 })
            foreach (var u in new[] { 0d, .2, .5, .8, 1 })
            {
                var chart = surface.ActiveSurfaceBounds;
                var position = surface.Evaluate(chart.U.Evaluate(u), chart.V.Evaluate(v));
                await Assert.That(position.OffsetFrom(Point(native, index)).Length).IsLessThan(2e-7);
                index += 3;
            }
        await CheckMeshCoverage(result);
    }

    /// <summary>Replays the native zero projected tangent, meeting rails, and missing edge use failures.</summary>
    [Test]
    [Arguments("blend-zero")]
    [Arguments("blend-corner")]
    [Arguments("blend-unrelated")]
    public async Task Should_reject_the_native_blend_failures_without_changing_the_body(string key)
    {
        var native = (await Reference())[key];
        var source = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        var (firstFace, firstEdge) = LocateBoundary(source, native, 0);
        var (secondFace, secondEdge) = LocateBoundary(source, native, 9);
        source = OrientBoxEdge(source, firstEdge, Point(native, 0));
        source = OrientBoxEdge(source, secondEdge, Point(native, 9));
        Action attempt = () => source.AddBoundaryBlend(firstFace, firstEdge, secondFace, secondEdge);
        await Assert.That(native[18]).IsEqualTo(0);
        if (key == "blend-unrelated")
            await Assert.That(attempt).Throws<ArgumentException>();
        else
            await Assert.That(attempt).Throws<ArithmeticException>();
        await Assert.That(source.Faces.Length).IsEqualTo((int)native[19]);
        await Assert.That(source.IsManifoldSolid).IsTrue();
    }

    /// <summary>Compares the swing normalization, individual continuity patches, periodic seams and solid census.</summary>
    [Test]
    [Arguments("swung-periodic")]
    [Arguments("swung-double-periodic")]
    [Arguments("swung-turn")]
    [Arguments("swung-two-contacts")]
    public async Task Should_match_the_native_swung_topology_and_charts(string key)
    {
        ICurve3d path = key switch
        {
            "swung-turn" => new BSplineCurve(1, [new(2, -1, 0), new(3, 0, 0), new(4, 2, 0)], [0, 0, .5, 1, 1]),
            "swung-two-contacts" => new BSplineCurve(2, [new(2, 1, 0), new(4, -3, 0), new(6, 1, 0)], [0, 0, 0, 1, 1, 1]),
            _ => Circle(section: false),
        };
        ICurve3d profile = key == "swung-double-periodic" ? Circle(section: true) : new LineSegment3d(new(2, 0, 0), new(3, 0, 4));
        var record = BrepOperations.CreateSwungSheets([CurveConverter.ToRecord(path)], [CurveConverter.ToRecord(profile)]);
        var native = (await Reference())[key];
        var body = await RoundTrip(record);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Regions.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[4] == 1);
        await Assert.That(BrepOperations.Measure(record, 1e-7).SurfaceArea).IsEqualTo(native[5]).Within(2e-5);
        if (body.IsManifoldSolid)
            await Assert.That(body.GetVolume(1e-7)).IsEqualTo(native[^1]).Within(2e-5);

        var sorted = body.Faces.ToArray().Select(face => face.Surface).OrderBy(surface => surface.ActiveSurfaceBounds.Min.X)
            .ThenBy(surface => surface.ActiveSurfaceBounds.Min.Y).ToArray();
        var index = 6;
        foreach (var surface in sorted)
        {
            var chart = surface.ActiveSurfaceBounds;
            await Assert.That(chart).IsEqualTo(new Bounds2d(native[index], native[index + 1], native[index + 2], native[index + 3]));
            index += 4;
            foreach (var (u, v) in new[] { (.5, .5), (.1, .25), (.8, .65) })
            {
                var position = surface.Evaluate(chart.U.Evaluate(u), chart.V.Evaluate(v));
                await Assert.That(position.OffsetFrom(Point(native, index)).Length).IsLessThan(2e-6);
                index += 3;
            }
        }
        await CheckMeshCoverage(record);
    }

    private static (BrepFaceId Face, BrepEdgeId Edge) LocateBoundary(Brep body, double[] native, int offset)
    {
        var start = Point(native, offset);
        var end = Point(native, offset + 3);
        var center = Point(native, offset + 6);
        var edge = Array.FindIndex(body.Edges.ToArray(), candidate =>
            candidate.Curve.Evaluate(candidate.Interval.Min) == start && candidate.Curve.Evaluate(candidate.Interval.Max) == end ||
            candidate.Curve.Evaluate(candidate.Interval.Min) == end && candidate.Curve.Evaluate(candidate.Interval.Max) == start);
        var face = Array.FindIndex(body.Faces.ToArray(), candidate =>
        {
            var chart = candidate.Surface.ActiveSurfaceBounds;
            return candidate.Surface.Evaluate(chart.U.Midpoint, chart.V.Midpoint) == center;
        });
        return (new(face), new(edge));
    }

    private static BSplineCurve Circle(bool section)
    {
        var w = Math.Sqrt(.5);
        (double X, double Y, double W)[] basis = [(1, 0, 1), (1, 1, w), (0, 1, 1), (-1, 1, w), (-1, 0, 1),
            (-1, -1, w), (0, -1, 1), (1, -1, w), (1, 0, 1)];
        return new(2, Array.ConvertAll(basis, p => section ? new Point3d(3 + p.X, 0, p.Y) : new(p.X, p.Y, 0)),
            [0, 0, 0, .25, .25, .5, .5, .75, .75, 1, 1, 1], Array.ConvertAll(basis, p => p.W));
    }

    private static Brep OrientBoxEdge(Brep source, BrepEdgeId id, Point3d start)
    {
        var edge = source.GetEdge(id);
        if (edge.Curve.Evaluate(0) == start)
            return source;
        var edges = source.Edges.ToArray();
        edges[id.Index] = edge with
        {
            Curve = new LineSegment3d(edge.Curve.Evaluate(1), edge.Curve.Evaluate(0)),
            StartVertex = edge.EndVertex,
            EndVertex = edge.StartVertex,
        };
        var loops = Array.ConvertAll(source.Loops.ToArray(), loop => new BrepLoop(
            Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).Select(trim => trim.Edge != id ? trim : trim with
            {
                IsReversed = !trim.IsReversed,
                ParameterCurve = new NormalizedCurveSpan(trim.ParameterCurve, 1, 0),
            }).ToArray(), loop.Vertex));
        return new(source.Vertices.ToArray(), edges, loops, source.Faces.ToArray(), source.Shells.ToArray(), source.Regions.ToArray());
    }

    private static async Task<Brep> RoundTrip(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        var again = record.Edges[0].Uses is null ? BrepConverter.ToRecord(body) : BrepConverter.ToRecordWithRadialUses(body);
        await Assert.That(JsonSerializer.Serialize(again)).IsEqualTo(json);
        return body;
    }

    private static async Task CheckMeshCoverage(BrepRecord record)
    {
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.025, maximumEdgeLength: .45)
        {
            UseStructuredFaceGrids = true,
        });
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
    }

    private static Point3d Point(double[] data, int i) => new(data[i], data[i + 1], data[i + 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("primitive_blend_and_swung", "TEDTOOLKIT_PRIMITIVE_BLEND_AND_SWUNG_REFERENCE");
}
