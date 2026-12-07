using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class SwungAndOffsetProfileTests
{
    /// <summary>Compares analytic and rational swung charts, normalization, shell census, and area with the native constructor.</summary>
    [Test]
    [Arguments("swung-line")]
    [Arguments("swung-fallback")]
    [Arguments("swung-pairs")]
    public async Task Should_keep_the_native_swung_sheet_charts_after_record_round_trip(string scenario)
    {
        ICurve3d profile = new LineSegment3d(new(2, 0, 0), new(3, 0, 4));
        (ICurve3d[] Paths, ICurve3d[] Profiles, double Scale) input = scenario switch
        {
            "swung-line" => ([new LineSegment3d(new(4, -2, 0), new(6, 2, 0))], [profile], 1.5),
            "swung-fallback" => ([new LineSegment3d(new(4, -2, 0), new(5, -1, 0))],
                [new LineSegment3d(new(2, 2, 0), new(2, 2, 3))], 1),
            _ => ([new BSplineCurve(2, [new(3, -2, 0), new(5, 0, 0), new(3, 2, 0)], [2, 2, 2, 5, 5, 5], [1, 1.5, 1]),
                new LineSegment3d(new(3, 2, 0), new(2, 4, 0))],
                [profile, new LineSegment3d(new(3, 0, 4), new(2, 0, 7))], 2),
        };
        var record = BrepOperations.CreateSwungSheets(Array.ConvertAll(input.Paths, CurveConverter.ToRecord),
            Array.ConvertAll(input.Profiles, CurveConverter.ToRecord), input.Scale);
        var native = (await Reference())[scenario];
        var body = await ReadSheet(record);
        await Assert.That(body.Vertices.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.Shells.Length).IsEqualTo((int)native[3]);
        await Assert.That(BrepOperations.Measure(record, 1e-8).SurfaceArea).IsEqualTo(native[4]).Within(2e-5);

        var surfaces = body.Faces.ToArray().Select(face => face.Surface).OrderBy(surface => Math.Round(Sample(surface, .5, .5).Z, 12))
            .ThenBy(surface => surface.ActiveSurfaceBounds.Min.Y).ToArray();
        for (var i = 0; i < surfaces.Length; i++)
        {
            var surface = surfaces[i];
            var chart = surface.ActiveSurfaceBounds;
            var index = 5 + 13 * i;
            await Assert.That(chart).IsEqualTo(new Bounds2d(native[index], native[index + 1], native[index + 2], native[index + 3]));
            foreach (var (u, v, start) in new[] { (.5, .5, 4), (.1, .25, 7), (.8, .65, 10) })
            {
                var point = AdvancedSplineGeometryParityTests.ReadPoint(native, index + start);
                await Assert.That(Sample(surface, u, v).OffsetFrom(point).Length).IsLessThan(2e-10);
            }
        }
    }

    /// <summary>Compares material outlines, holes, signed sides, rounded shells, and measured areas with SolidCore.</summary>
    [Test]
    [Arguments("offset-inset", 1d, CurveOffsetSide.Left, false, false)]
    [Arguments("offset-outer", 1d, CurveOffsetSide.Right, false, false)]
    [Arguments("offset-both", 1d, CurveOffsetSide.Both, false, false)]
    [Arguments("offset-inset-shell", 1d, CurveOffsetSide.Left, false, true)]
    [Arguments("offset-round-shell", 1d, CurveOffsetSide.Right, true, true)]
    [Arguments("offset-negative", -1d, CurveOffsetSide.Left, false, false)]
    [Arguments("offset-hole", .5d, CurveOffsetSide.Left, false, false)]
    public async Task Should_offset_closed_planar_profiles_and_keep_native_regions(
        string scenario, double distance, CurveOffsetSide side, bool rounded, bool shell)
    {
        var curves = Square();
        if (scenario == "offset-hole")
            curves = [.. curves, .. Polygon([new(3, 2, 0), new(3, 4, 0), new(5, 4, 0), new(5, 2, 0)])];
        var record = BrepOperations.CreateOffsetProfile(curves, distance, side, rounded, shell);
        var native = (await Reference())[scenario];
        var body = await ReadSheet(record);
        await Assert.That(body.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(body.Loops.Length).IsEqualTo((int)native[1]);
        await Assert.That(body.Faces.ToArray().All(face => face.Plane is not null)).IsTrue();
        await Assert.That(BrepOperations.Measure(record, 1e-8).SurfaceArea).IsEqualTo(native[2]).Within(2e-5);
        if (scenario == "offset-round-shell")
            await Assert.That(body.Edges.ToArray().Any(edge => edge.Curve is BSplineCurve spline && !spline.Weights.IsEmpty)).IsTrue();
    }

    /// <summary>Checks that each primitive rejects inputs which cannot define the requested geometry.</summary>
    [Test]
    public async Task Should_refuse_missing_or_undefined_geometry()
    {
        ICurve3d profile = new LineSegment3d(new(2, 0, 0), new(3, 0, 4));
        ICurve3d path = new LineSegment3d(new(0, -2, 0), new(0, 2, 0));
        await Assert.That(() => BrepPrimitives.CreateSwungSheets([], [profile])).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreateSwungSheets([path], [profile])).Throws<ArithmeticException>();
        await Assert.That(() => BrepPrimitives.CreateOffsetProfile([profile], 1)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.CreateOffsetProfile(Square(), 1, (CurveOffsetSide)0)).Throws<ArgumentOutOfRangeException>();
    }

    private static async Task<Brep> ReadSheet(BrepRecord record)
    {
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var json = JsonSerializer.Serialize(record);
        var body = BrepConverter.ToKernel(JsonSerializer.Deserialize<BrepRecord>(json)!, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsFalse();
        var mesh = BrepTessellator.TessellateAll(record, new BrepTessellationOptions(.02, maximumEdgeLength: .75));
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        return body;
    }

    private static Point3d Sample(BSplineSurface surface, double u, double v)
    {
        var chart = surface.ActiveSurfaceBounds;
        return surface.Evaluate(chart.U.Evaluate(u), chart.V.Evaluate(v));
    }

    private static CurveRecord[] Square() => Polygon([new(0, 0, 0), new(8, 0, 0), new(8, 6, 0), new(0, 6, 0)]);

    private static CurveRecord[] Polygon(Point3d[] points) => Enumerable.Range(0, points.Length)
        .Select(i => CurveConverter.ToRecord(new LineSegment3d(points[i], points[(i + 1) % points.Length]))).ToArray();

    private static Task<IReadOnlyDictionary<string, double[]>> Reference() =>
        SolidCoreReference.ReadObservations("swung_and_offset_profiles", "TEDTOOLKIT_SWUNG_AND_OFFSET_PROFILES_REFERENCE");
}
