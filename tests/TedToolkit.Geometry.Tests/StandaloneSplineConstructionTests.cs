using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class StandaloneSplineConstructionTests
{
    [Test]
    [Arguments("ruled-near")]
    [Arguments("ruled-rational")]
    [Arguments("ruled-u")]
    [Arguments("skin-two")]
    [Arguments("skin-rational")]
    [Arguments("bilinear")]
    [Arguments("extrusion-u")]
    [Arguments("extrusion-v")]
    public async Task Should_match_the_native_spline_grid(string scenario)
    {
        var (near, shifted, rational, straight, upper, end) = SplineSections();
        var ruling = scenario is "ruled-u" or "extrusion-u" ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
        var record = scenario switch
        {
            "ruled-near" => SurfaceOperations.CreateRuled(near, shifted),
            "ruled-rational" or "ruled-u" => SurfaceOperations.CreateRuled(rational, straight, ruling),
            "skin-two" => SurfaceOperations.CreateSkin([near, shifted]),
            "skin-rational" => SurfaceOperations.CreateSkin([rational, straight, upper, end]),
            "bilinear" => SurfaceOperations.CreateBilinear(default, new(10, 0, 0), new(0, 12, 0), new(10, 12, 3)),
            _ => SurfaceOperations.CreateExtrusion(rational, new(2, -3, 6), ruling == SurfaceParameterAxis.U ? -14 : 14, ruling),
        };
        var surface = (BSplineSurface)SurfaceConverter.ToKernel(record);
        var native = (await LoftCircleMatchingTests.ReadNative())["standalone-" + scenario];
        var chart = surface.ActiveSurfaceBounds;
        await Assert.That(chart.Min.X).IsEqualTo(native[0]).Within(1e-12);
        await Assert.That(chart.Min.Y).IsEqualTo(native[1]).Within(1e-12);
        await Assert.That(chart.Max.X).IsEqualTo(native[2]).Within(1e-12);
        await Assert.That(chart.Max.Y).IsEqualTo(native[3]).Within(1e-12);
        var index = 4;
        foreach (var u in new[] { 0d, .137, .4002, .723, 1 })
            foreach (var v in new[] { 0d, .193, .4002, .834, 1 })
            {
                var actual = surface.Evaluate(chart.Min.X + (chart.Max.X - chart.Min.X) * u, chart.Min.Y + (chart.Max.Y - chart.Min.Y) * v);
                var expected = new Point3d(native[index], native[index + 1], native[index + 2]);
                await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-8);
                index += 3;
            }

        if (scenario.StartsWith("ruled", StringComparison.Ordinal))
        {
            await Assert.That(ruling == SurfaceParameterAxis.U ? surface.DegreeU : surface.DegreeV).IsEqualTo(1);
            Point3d At(double fraction) => ruling == SurfaceParameterAxis.U
                ? surface.Evaluate(fraction, .37)
                : surface.Evaluate(.37, fraction);
            var start = At(0);
            await Assert.That(At(.61).OffsetFrom(start).Cross(At(1).OffsetFrom(start)).Length).IsLessThan(1e-10);
            if (scenario == "ruled-near")
                await Assert.That(surface.KnotsU[3]).IsEqualTo(.4002).Within(1e-12);
        }
        else if (scenario.StartsWith("skin", StringComparison.Ordinal))
            await Assert.That(surface.DegreeU).IsEqualTo(scenario == "skin-two" ? 1 : 3);
        else if (scenario == "bilinear")
        {
            await Assert.That(surface.DegreeU).IsEqualTo(1);
            await Assert.That(surface.DegreeV).IsEqualTo(1);
            await Assert.That(surface.Evaluate(.5, .5)).IsEqualTo(new Point3d(5, 6, .75));
        }
        else
        {
            var start = ruling == SurfaceParameterAxis.U ? surface.Evaluate(0, 3.2) : surface.Evaluate(3.2, 0);
            var endPoint = ruling == SurfaceParameterAxis.U ? surface.Evaluate(1, 3.2) : surface.Evaluate(3.2, 1);
            var expected = ruling == SurfaceParameterAxis.U ? new Vector3d(-4, 6, -12) : new Vector3d(4, -6, 12);
            await Assert.That(endPoint.OffsetFrom(start).Subtract(expected).Length).IsLessThan(1e-12);
        }
    }

    [Test]
    [Arguments("tilted", 32d)]
    [Arguments("annulus", 21d * Math.PI)]
    [Arguments("islands", 71d)]
    public async Task Should_match_native_planar_faces_and_preserve_boundary_topology(string scenario, double expectedArea)
    {
        CurveRecord[] curves = scenario switch
        {
            "tilted" => TiltedOutline(),
            "annulus" => [new CircleRecord(new(4, 2, 1), new(1, 0, 0), new(0, -1, 0), 2),
                new CircleRecord(new(4, 2, 1), new(1, 0, 0), new(0, 1, 0), 5)],
            _ => [.. Rectangle(3, 3, 4, 4), .. Rectangle(15, 0, 18, 2), .. Rectangle(0, 0, 10, 10), .. Rectangle(2, 2, 8, 8)],
        };
        var record = BrepOperations.CreatePlanarFaces(curves);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var body = BrepConverter.ToKernel(record, validateTopology: true);
        var native = (await LoftCircleMatchingTests.ReadNative())["standalone-planar-" + scenario];
        await Assert.That(record.Faces.Length).IsEqualTo((int)native[0]);
        await Assert.That(record.Edges.Length).IsEqualTo((int)native[1]);
        await Assert.That(record.Vertices.Length).IsEqualTo((int)native[2]);
        await Assert.That(body.IsManifoldSolid).IsFalse();
        var measuredFaces = new (double Area, int Loops)[record.Faces.Length];
        for (var i = 0; i < measuredFaces.Length; i++)
        {
            var id = new BrepFaceId(i);
            await Assert.That(body.GetFace(id).Plane is not null).IsTrue();
            await Assert.That(body.TryGetFaceAreaCentroid(id, out var measured, 1e-8)).IsTrue();
            measuredFaces[i] = (measured.Area, record.Faces[i].Loops.Length);
        }
        Array.Sort(measuredFaces, (a, b) => a.Area.CompareTo(b.Area));
        for (var i = 0; i < measuredFaces.Length; i++)
        {
            await Assert.That(measuredFaces[i].Area).IsEqualTo(native[3 + 2 * i]).Within(1e-6);
            await Assert.That(measuredFaces[i].Loops).IsEqualTo((int)native[4 + 2 * i]);
        }
        await Assert.That(measuredFaces.Sum(face => face.Area)).IsEqualTo(expectedArea).Within(1e-6);
        for (var i = 0; i < record.Edges.Length; i++)
            await Assert.That(body.GetRadialEdgeUses(new(i)).Length).IsEqualTo(1);

        var mesh = BrepTessellator.TessellateAll(record);
        await Assert.That(mesh.GetFacesWithTriangles(record.Faces.Length).All(covered => covered)).IsTrue();
        var meshArea = mesh.Triangles.Sum(triangle =>
        {
            var a = Point(mesh.Vertices[triangle.A]);
            var b = Point(mesh.Vertices[triangle.B]);
            var c = Point(mesh.Vertices[triangle.C]);
            return .5 * b.OffsetFrom(a).Cross(c.OffsetFrom(a)).Length;
        });
        await Assert.That(meshArea).IsEqualTo(expectedArea).Within(scenario == "annulus" ? .05 : 1e-8);
    }

    [Test]
    public async Task Should_refuse_insufficient_sections_and_invalid_planar_boundaries()
    {
        var native = await LoftCircleMatchingTests.ReadNative();
        await Assert.That(native["standalone-skin-refusals"]).IsEquivalentTo(new[] { 1d, 1d });
        await Assert.That(() => SurfaceOperations.CreateSkin([])).Throws<ArgumentException>();
        await Assert.That(() => SurfaceOperations.CreateSkin([SplineSections().Near])).Throws<ArgumentException>();

        await Assert.That(native["standalone-extrusion-refusals"]).IsEquivalentTo(new[] { 1d, 1d });
        var profile = SplineSections().Rational;
        await Assert.That(() => SurfaceOperations.CreateExtrusion(profile, default, 1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceOperations.CreateExtrusion(profile, new(0, 0, 1), 1, (SurfaceParameterAxis)42))
            .Throws<ArgumentOutOfRangeException>();

        await Assert.That(native["standalone-planar-refusals"]).IsEquivalentTo(new[] { 1d, 1d, 1d, 1d });
        CurveRecord[] bow = Polygon([default, new(4, 4, 0), new(0, 4, 0), new(4, 0, 0)]);
        CurveRecord[] warped = Polygon([default, new(4, 0, 0), new(4, 4, 1), new(0, 4, 0)]);
        await Assert.That(() => BrepOperations.CreatePlanarFaces([])).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.CreatePlanarFaces(TiltedOutline().AsSpan(0, 3))).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.CreatePlanarFaces(bow)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.CreatePlanarFaces(warped)).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.CreatePlanarFaces(TiltedOutline(), cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static (SplineCurveRecord Near, SplineCurveRecord Shifted, SplineCurveRecord Rational, SplineCurveRecord Straight,
        SplineCurveRecord Upper, SplineCurveRecord End) SplineSections() =>
        (new(2, [default, new(1, 2, 0), new(3, -1, 0), new(5, 0, 0)], [0, 0, 0, .4, 1, 1, 1], []),
            new(2, [new(2, 0, 5), new(2, 1, 5), new(5, 2, 5), new(6, 0, 5)], [0, 0, 0, .4004, 1, 1, 1], []),
            new(2, [default, new(2, 3, 1), new(5, 0, 0)], [2, 2, 2, 6, 6, 6], [1, .7, 1]),
            new(1, [new(1, -1, 4), new(7, 2, 4)], [5, 5, 14, 14], []),
            new(2, [new(2, 0, 11), new(4, 1, 11), new(8, 2, 11)], [4, 4, 4, 9, 9, 9], [1, 1.1, 1]),
            new(2, [new(3, -1, 17), new(5, 2, 17), new(8, -2, 17)], [0, 0, 0, 1, 1, 1], [1, .9, 1]));

    private static CurveRecord[] TiltedOutline()
    {
        static Coordinate3 Tilt(double x, double y) => new(x + 5, y * .8 - 2, y * .6 + 10);
        var a = Tilt(0, 0);
        var b = Tilt(8, 0);
        var c = Tilt(8, 4);
        var d = Tilt(0, 4);
        return [new SegmentRecord(c, d), new SegmentRecord(b, a), new SegmentRecord(d, a), new SegmentRecord(b, c)];
    }

    private static CurveRecord[] Rectangle(double x, double y, double endX, double endY) =>
        Polygon([new(x, y, 0), new(endX, y, 0), new(endX, endY, 0), new(x, endY, 0)]);

    private static CurveRecord[] Polygon(Coordinate3[] points) => points
        .Select((point, index) => (CurveRecord)new SegmentRecord(point, points[(index + 1) % points.Length])).ToArray();

    private static Point3d Point(Coordinate3 point) => new(point.X, point.Y, point.Z);
}
