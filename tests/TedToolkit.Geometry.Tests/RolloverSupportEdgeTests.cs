namespace TedToolkit.Geometry.Tests;

internal sealed class RolloverSupportEdgeTests
{
    private const double Tolerance = 1e-6;
    private static readonly Bounds2d Domain = new(-2, -2, 2, 2);
    private static readonly Point3d Origin = default;
    private static readonly Vector3d X = new(1, 0, 0);
    private static readonly Vector3d Y = new(0, 1, 0);
    private static readonly Vector3d Z = new(0, 0, 1);

    [Test]
    [Arguments("line")]
    [Arguments("reverse")]
    [Arguments("first-of-two")]
    [Arguments("swapped-first-of-two")]
    [Arguments("two-branches")]
    [Arguments("overlap")]
    [Arguments("curved")]
    [Arguments("contact-at-anchor")]
    [Arguments("missing-cut")]
    [Arguments("off-start")]
    [Arguments("coincident")]
    public async Task Should_build_and_orient_the_support_edge_like_the_pinned_rollover_helper(string key)
    {
        var native = await SolidCoreReference.ReadObservations("rollover_support_edge", "TEDTOOLKIT_ROLLOVER_SUPPORT_EDGE_REFERENCE");
        var expected = native[key];
        var (first, second, limit, start) = MakeCase(key);
        var built = ExactRoundBuilder.TryCreateRolloverSupportEdge(first, second, limit, start, out var result, Tolerance);
        await Assert.That(built).IsEqualTo(expected[0] == 1).Because(key);
        if (!built)
        {
            await Assert.That(result).IsNull();
            return;
        }

        await Assert.That(expected[1]).IsEqualTo(1);
        var section = result!.Section;
        var curve = section.Curve;
        var range = result.Interval;
        var endPoint = new Point3d(expected[2], expected[3], expected[4]);
        await AssertNear(curve.Evaluate(range.Min), start);
        await AssertNear(curve.Evaluate(range.Max), endPoint);
        var onLimit = result.EndParameters;
        await AssertNear(curve.Evaluate(range.Max), limit.Evaluate(onLimit.X, onLimit.Y));

        var previous = range.Min;
        for (var i = 0; i <= 8; i++)
        {
            var index = 5 + i * 3;
            var model = new Point3d(expected[index], expected[index + 1], expected[index + 2]);
            if (key == "curved")
            {
                var hit = curve.DropPoint(model, new(CurvePointQuery.Intersect, Tolerance)).Solution;
                await Assert.That(hit).IsNotNull();
                await Assert.That(hit!.Value.Parameters.Min).IsGreaterThanOrEqualTo(previous);
                previous = hit.Value.Parameters.Min;
                await AssertNear(hit.Value.Point, model);
            }
            else
                await AssertNear(curve.Evaluate(range.Evaluate(i / 8d)), model);

            var t = range.Evaluate(i / 8d);
            var a = section.FirstParameters.Evaluate(t);
            var b = section.SecondParameters.Evaluate(t);
            var point = curve.Evaluate(t);
            await AssertNear(first.Evaluate(a.X, a.Y), point);
            await AssertNear(second.Evaluate(b.X, b.Y), point);
        }
        await Assert.That(section.FirstParameters.DomainStart).IsEqualTo(curve.DomainStart);
        await Assert.That(section.FirstParameters.DomainEnd).IsEqualTo(curve.DomainEnd);
        await Assert.That(section.SecondParameters.DomainStart).IsEqualTo(curve.DomainStart);
        await Assert.That(section.SecondParameters.DomainEnd).IsEqualTo(curve.DomainEnd);
        if (key == "contact-at-anchor")
        {
            await Assert.That(range).IsEqualTo(new ParameterInterval(expected[32], expected[33]));
            await Assert.That(curve.ControlPoints[0]).IsEqualTo(curve.ControlPoints[^1]);
        }
        else
            await Assert.That(range).IsEqualTo(new ParameterInterval(curve.DomainStart, curve.DomainEnd));
        if (key == "curved")
        {
            for (var i = 0; i <= 20; i++)
            {
                var p = curve.Evaluate(range.Evaluate(i / 20d));
                await Assert.That(p.Y).IsEqualTo(p.X * p.X / 4).Within(Tolerance);
            }
        }
    }

    private static (BSplineSurface First, BSplineSurface Second, BSplineSurface Limit, Point3d Start) MakeCase(string key)
    {
        var yz = Plane(Origin, Y, Z);
        var zx = Plane(Origin, Z, X);
        var xy = Plane(Origin, X, Y);
        var origin = new Point3d(0, 0, .3);
        return key switch
        {
            "line" => (yz, zx, xy, new(0, 0, 1)),
            "reverse" => (yz, zx, xy, new(0, 0, -1)),
            "first-of-two" => (yz, zx, Quadratic([3, -5, 3], cutter: true), origin),
            "swapped-first-of-two" => (zx, yz, Quadratic([3, -5, 3], cutter: true), origin),
            "two-branches" => (yz, Quadratic([3, -5, 3], cutter: true), zx, new(0, .6, 1)),
            "overlap" => (yz, zx, new PlanarSurface3d(Origin, Z, X).CreatePatch(new(-.4, -1, .8, 1)), origin),
            "curved" => (xy, Quadratic([1, -1, 1], cutter: false), Plane(new(.5, 0, 0), Y, Z), new(-.75, .140625, 0)),
            "contact-at-anchor" => (yz, zx, xy, Origin),
            "missing-cut" => (yz, zx, Plane(new(0, 0, 4), X, Y), new(0, 0, 1)),
            "off-start" => (yz, zx, xy, new(.05, 0, 1)),
            "coincident" => (yz, yz, xy, new(0, 0, 1)),
            _ => throw new ArgumentOutOfRangeException(nameof(key)),
        };
    }

    private static BSplineSurface Plane(Point3d origin, Vector3d u, Vector3d v) =>
        new PlanarSurface3d(origin, u, v).CreatePatch(Domain);

    private static BSplineSurface Quadratic(double[] values, bool cutter)
    {
        var points = new Point3d[6];
        for (var i = 0; i < values.Length; i++)
        {
            var p = -2d + 2 * i;
            points[i * 2] = cutter ? new(values[i], -1, p) : new(p, values[i], -1);
            points[i * 2 + 1] = cutter ? new(values[i], 1, p) : new(p, values[i], 1);
        }
        return new(2, 1, points, [-2, -2, -2, 2, 2, 2], [-1, -1, 1, 1]);
    }

    private static async Task AssertNear(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2 * Tolerance).Because($"{actual} vs {expected}");
}
