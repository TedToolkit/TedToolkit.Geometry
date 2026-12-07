using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarDraftWallTests
{
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("tangent-outward", CurveOffsetCorner.LinearExtension, false, true)]
    [Arguments("extend-outward", CurveOffsetCorner.CurveExtension, true, true)]
    [Arguments("tangent-uncapped", CurveOffsetCorner.LinearExtension, false, false)]
    [Arguments("extend-spline-line", CurveOffsetCorner.CurveExtension, false, true)]
    [Arguments("chamfer-outward", CurveOffsetCorner.Chamfer, false, true)]
    public async Task Should_match_the_rectangular_draft_corner_topology_and_measures(
        string key, CurveOffsetCorner corner, bool down, bool cap)
    {
        var profile = Rectangle(20, 10);
        BSplineCurve? authored = null;
        if (key == "extend-spline-line")
        {
            authored = new(2, [default, new(4, 0, 0), new(20, 0, 0)], [2, 2, 2, 5, 5, 5]);
            profile[0] = authored;
        }
        var body = BrepPrimitives.CreateExtrusion(profile, down ? Z.Scale(-1) : Z, 10, new(-10, corner), cap);
        await DirectionalExtrusionTests.Compare(body, key, meshFaces: true);
        if (corner != CurveOffsetCorner.Chamfer)
            await CheckAnalyticFacesAndTrimLifts(body);
        if (authored is not null)
        {
            var edge = body.Edges.ToArray().Single(edge => edge.Interval == new ParameterInterval(2, 5));
            await Assert.That(edge.Curve.Evaluate(3.25)).IsEqualTo(authored.Evaluate(3.25));
        }
    }

    [Test]
    public async Task Should_keep_the_planar_walls_of_a_draft_whose_axis_snaps_to_Z()
    {
        const double lean = .12;
        var (sin, cos) = Math.SinCos(lean);
        var profile = DirectionalExtrusionTests.Lines(Array.ConvertAll(RectanglePoints(20, 10), point =>
            new Point3d(point.X * cos, point.Y, -point.X * sin)));
        var body = BrepPrimitives.CreateExtrusion(profile, new(sin, 0, cos), 10, new(-5, CurveOffsetCorner.CurveExtension));
        await DirectionalExtrusionTests.Compare(body, "extend-lean", meshFaces: true);
        await CheckAnalyticFacesAndTrimLifts(body);
    }

    [Test]
    [Arguments("tangent-ridge", CurveOffsetCorner.LinearExtension, 10d, 10d)]
    [Arguments("extend-apex", CurveOffsetCorner.CurveExtension, 3d, 45d)]
    [Arguments("tangent-wedge", CurveOffsetCorner.LinearExtension, 2d, 5d)]
    [Arguments("extend-wedge", CurveOffsetCorner.CurveExtension, 2d, 5d)]
    [Arguments("ridge-over-tolerance", CurveOffsetCorner.LinearExtension, 10d, 45d)]
    [Arguments("ridge-to-apex", CurveOffsetCorner.LinearExtension, 10d, 45d)]
    public async Task Should_close_a_draft_wall_early_and_keep_shared_ridges(
        string key, CurveOffsetCorner corner, double height, double angle)
    {
        var profile = key switch
        {
            "tangent-ridge" => Rectangle(20, 2),
            "extend-apex" => DirectionalExtrusionTests.Lines([default, new(4, 0, 0), new(0, 3, 0)]),
            "ridge-over-tolerance" => Rectangle(2 + 1e-3, 2),
            "ridge-to-apex" => Rectangle(2 + 1e-12, 2),
            _ => DirectionalExtrusionTests.Lines([new(0, -2, 0), new(20, -.01, 0), new(20, .01, 0), new(0, 2, 0)]),
        };
        var body = BrepPrimitives.CreateExtrusion(profile, Z, height, new(angle, corner));
        await DirectionalExtrusionTests.Compare(body, key, meshFaces: true);
        await CheckAnalyticFacesAndTrimLifts(body);
        if (key.EndsWith("wedge", StringComparison.Ordinal))
        {
            var slope = 1.99 / 20;
            var z = .01 / (Math.Tan(double.DegreesToRadians(5)) * (Math.Sqrt(1 + slope * slope) - slope));
            await Assert.That(body.Vertices.ToArray().Any(vertex => Math.Abs(vertex.Point.Z - z) < 1e-8)).IsTrue();
        }
    }

    [Test]
    [Arguments("ridge-at-far-end", ExtrusionCornerRefusal.WallCloses)]
    [Arguments("sub-tolerance-ridge", ExtrusionCornerRefusal.WallCloses)]
    [Arguments("freeform-corner", ExtrusionCornerRefusal.NotExact)]
    public async Task Should_report_the_corner_and_kind_of_an_unresolved_draft(string key, ExtrusionCornerRefusal expected)
    {
        var profile = key switch
        {
            "ridge-at-far-end" => Rectangle(20, 2),
            "sub-tolerance-ridge" => Rectangle(2 + 0.75e-5, 2),
            _ => Rectangle(20, 10),
        };
        var angle = key switch
        {
            "ridge-at-far-end" => double.RadiansToDegrees(Math.Atan(.1)),
            "sub-tolerance-ridge" => 45,
            _ => -10,
        };
        var corner = CurveOffsetCorner.LinearExtension;
        if (key == "freeform-corner")
        {
            profile[0] = new BSplineCurve(2, [default, new(10, -.5, 0), new(20, 0, 0)], [0, 0, 0, 1, 1, 1]);
            corner = CurveOffsetCorner.CurveExtension;
        }
        var native = (await DirectionalExtrusionTests.ReadNative())["extrusion-" + key];
        await Assert.That(native[0]).IsEqualTo(-1d);
        await Assert.That(native[1]).IsEqualTo(expected == ExtrusionCornerRefusal.WallCloses ? 3d : 2d);
        try
        {
            _ = BrepPrimitives.CreateExtrusion(profile, Z, 10, new(angle, corner));
            throw new InvalidOperationException("The draft should have refused the corner.");
        }
        catch (ExtrusionCornerException failure)
        {
            await Assert.That(failure.Reason).IsEqualTo(expected);
            var point = new Point3d(native[2], native[3], native[4]);
            if (expected == ExtrusionCornerRefusal.NotExact)
                await Assert.That(failure.Corner).IsEqualTo(point);
            else
            {
                // Either of the two short walls can be examined first at a simultaneous ridge closure.
                var closing = new[] { profile[1].Evaluate(profile[1].DomainStart), profile[3].Evaluate(profile[3].DomainStart) };
                await Assert.That(closing.Contains(point)).IsTrue();
                await Assert.That(closing.Contains(failure.Corner)).IsTrue();
            }
        }
    }

    private static ICurve3d[] Rectangle(double a, double b) => DirectionalExtrusionTests.Lines(RectanglePoints(a, b));

    private static Point3d[] RectanglePoints(double a, double b) => [default, new(a, 0, 0), new(a, b, 0), new(0, b, 0)];

    private static async Task CheckAnalyticFacesAndTrimLifts(Brep body)
    {
        var record = BrepConverter.ToRecordWithRadialUses(body);
        var mesh = BrepTessellator.TessellateAll(record);
        await Assert.That(mesh.EdgeVertices.All(nodes => nodes.Length >= 2)).IsTrue();
        foreach (var face in body.Faces.ToArray())
        {
            var plane = face.Plane;
            await Assert.That(plane).IsNotNull();
            foreach (var use in body.GetLoop(face.Loops[0]).Edges.ToArray())
            {
                var edge = body.GetEdge(use.Edge);
                var trim = use.ParameterCurve!;
                foreach (var fraction in new[] { .15, .42, .81 })
                {
                    var parameter = edge.Interval.Evaluate(fraction);
                    var uv = trim.Evaluate(parameter);
                    var lifted = plane!.Evaluate(uv.X, uv.Y);
                    await Assert.That(lifted.OffsetFrom(edge.Curve.Evaluate(parameter)).Length).IsLessThanOrEqualTo(1e-11);
                }
            }
        }
    }
}
