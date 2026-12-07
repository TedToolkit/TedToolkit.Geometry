using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.OpsTests;

internal sealed class PortableBlendAndPlanarPathTests
{
    /// <summary>Compares the isolated section blend and the measured seam on each independent support.</summary>
    [Test]
    [Arguments("blend-g0", SectionBlendContinuity.G0, SectionBlendContinuity.G0, 0d, 0d, 0d)]
    [Arguments("blend-g3", SectionBlendContinuity.G3, SectionBlendContinuity.G3, 0d, 0d, 0d)]
    [Arguments("blend-mixed", SectionBlendContinuity.G1, SectionBlendContinuity.G2, .4d, -.3d, .5d)]
    public async Task Should_report_both_seams_of_the_portable_section_blend(string key,
        SectionBlendContinuity first, SectionBlendContinuity last, double startCrown, double endCrown, double slope)
    {
        var start = Support(-2, 0, 0, 0, first);
        var end = Support(3, 5, 1, slope, last);
        var options = new EdgeBlendOptions(5, 1e-5, new(1e-7, 1e-6, 1e-5, 1e-5, 1e-5), startCrown, endCrown);
        var (record, seamA, seamB) = BrepOperations.BlendEdges(start, end, options);
        var body = await RoundTrip(record);
        await Assert.That(record.Faces.Length).IsEqualTo(1);
        await Assert.That(record.Faces[0].SurfaceLabel is SectionBlendDefinitionRecord).IsTrue();
        var native = (await Reference())[key];
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[0]).Within(5e-5);
        var spline = body.Faces[0].Surface;
        var referenceStart = ReadPoint(native, 1);
        var chart = spline.ActiveSurfaceBounds;
        var reverseV = spline.Evaluate(chart.Min.X, chart.Max.Y).OffsetFrom(referenceStart).Length <
            spline.Evaluate(chart.Min.X, chart.Min.Y).OffsetFrom(referenceStart).Length;
        var row = 1;
        foreach (var u in new[] { 0d, .22, .67, 1 })
            foreach (var v in new[] { 0d, .17, .7, 1 })
            {
                var point = spline.Evaluate(chart.U.Evaluate(u), chart.V.Evaluate(reverseV ? 1 - v : v));
                await Assert.That(point.OffsetFrom(ReadPoint(native, row)).Length).IsLessThan(2e-7);
                row += 3;
            }
        foreach (var seam in new[] { seamA, seamB })
        {
            await Assert.That(seam.OrderAtStations is { } grade ? (int)grade : -1).IsEqualTo((int)native[row]);
            await Assert.That(seam.Stations.Length).IsEqualTo((int)native[row + 1]);
            var measured = seam.Stations.Span[seam.Stations.Length / 2].Measure;
            await Assert.That(measured.Point.OffsetFrom(ReadPoint(native, row + 2)).Length).IsLessThan(2e-7);
            double[] differences = [measured.Gap, measured.NormalAngleRadians, measured.CurvatureJump,
                measured.CurvatureChangeJump, measured.CurvatureChangeRateJump];
            for (var i = 0; i < differences.Length; i++)
                await Assert.That(differences[i]).IsEqualTo(native[row + 5 + i]).Within(2e-5);
            row += 10;
        }
        await Assert.That(start.Body.Faces.Length).IsEqualTo(1);
        await Assert.That(end.Body.Faces.Length).IsEqualTo(1);
    }

    /// <summary>Checks open profile sweeps, cap selection, and the circular miter after portable exchange.</summary>
    [Test]
    [Arguments("path-open", SweepEndCaps.None)]
    [Arguments("path-start", SweepEndCaps.Start)]
    [Arguments("path-end", SweepEndCaps.End)]
    [Arguments("path-capped", SweepEndCaps.Both)]
    [Arguments("path-miter", SweepEndCaps.Both)]
    [Arguments("path-open-profile", SweepEndCaps.Both)]
    public async Task Should_match_the_native_planar_path_sweep(string key, SweepEndCaps caps)
    {
        var openProfile = key == "path-open-profile";
        CurveRecord[] profile = openProfile
            ? [Line(default, new(1, 0, 0)), Line(new(1, 0, 0), new(1, 1, 0))]
            : [CurveConverter.ToRecord(new Circle3d(Frame3d.Identity, 1))];
        var path = key == "path-miter"
            ? new[] { Line(default, new(0, 0, 10)), Line(new(0, 0, 10), new(5, 0, 15)) }
            : new[] { Line(default, new(0, 0, 10)) };
        var record = BrepOperations.SweepAlongPlanarPath(profile, path, centerProfile: !openProfile, caps);
        var body = await RoundTrip(record);
        var native = (await Reference())[key];
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Regions.Length).IsEqualTo((int)native[3]);
        await Assert.That(body.IsManifoldSolid).IsEqualTo(native[4] == 1);
        await Assert.That(body.GetSurfaceArea(1e-8)).IsEqualTo(native[5]).Within(2e-5);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(native[6]).Within(2e-5);
        var tess = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02, maximumEdgeLength: .5));
        await Assert.That(tess.GetFacesWithTriangles(body.Faces.Length).All(covered => covered)).IsTrue();
    }

    private static EdgeBlendSide Support(double left, double right, double height, double slope, SectionBlendContinuity continuity)
    {
        var rail = left < 0 ? right : left;
        Point3d Point(double x, double y) => new(x, y, height + (x - rail) * slope);
        Point3d[] points = [Point(left, 0), Point(right, 0), Point(right, 3), Point(left, 3)];
        var curves = Enumerable.Range(0, points.Length).Select(i => Line(points[i], points[(i + 1) % points.Length])).ToArray();
        var record = BrepOperations.CreatePlanarFaces(curves);
        var body = BrepConverter.ToKernel(record);
        var edge = body.ClosestEdgeTo(Point(rail, 1.5))!.Value.Edge!.Value;
        return new(record, edge, continuity);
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

    private static CurveRecord Line(Point3d start, Point3d end) => CurveConverter.ToRecord(new LineSegment3d(start, end));

    private static Point3d ReadPoint(double[] row, int i) => new(row[i], row[i + 1], row[i + 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("portable_blend_and_path", "TEDTOOLKIT_PORTABLE_BLEND_AND_PATH_REFERENCE");
}
