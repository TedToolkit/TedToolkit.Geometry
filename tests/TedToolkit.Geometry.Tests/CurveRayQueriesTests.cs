namespace TedToolkit.Geometry.Tests;

internal sealed class CurveRayQueriesTests
{
    /// <summary>Compares both closest points, distance, and original curve parameters with the pinned ray query.</summary>
    [Test]
    [Arguments("forward")]
    [Arguments("away")]
    [Arguments("trim")]
    [Arguments("cubic")]
    [Arguments("circle")]
    public async Task Should_find_the_closest_pair_for_a_forward_ray(string scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"curve-ray-{scenario}"];
        var origin = ReadPoint(native, 2);
        var direction = new Vector3d(native[5], native[6], native[7]);
        ICurve3d curve = scenario switch
        {
            "cubic" => new BSplineCurve(3, [default, new(1, 2, 0), new(2, -.5, 0), new(3, 1, 0)],
                [0, 0, 0, 0, 1, 1, 1, 1]),
            "circle" => new CircularArc3d(new(Frame3d.Identity, 2), .2, 1.4),
            _ => new LineSegment3d(default, new(1, 0, 0)),
        };
        ParameterInterval? domain = scenario == "trim" ? new(.2, .6) : null;
        var result = curve.FindClosestPointToRay(origin, direction, interval: domain);
        await Assert.That(result.HasValue).IsTrue();
        var hit = result!.Value;
        var nativeParameter = scenario == "circle" ? Math.Atan2(native[9], native[8]) : native[0];
        await Assert.That(hit.Parameter).IsEqualTo(nativeParameter).Within(2e-6);
        await Assert.That(hit.Distance).IsEqualTo(native[1]).Within(2e-7);
        await Assert.That(hit.Point.OffsetFrom(ReadPoint(native, 8)).Length).IsLessThan(2e-6);
        await Assert.That(hit.PointOnRay.OffsetFrom(ReadPoint(native, 11)).Length).IsLessThan(2e-6);
        await Assert.That(hit.Point.OffsetFrom(curve.Evaluate(hit.Parameter, hit.Side)).Length).IsLessThan(2e-12);
        await Assert.That(hit.PointOnRay.OffsetFrom(origin).Dot(direction)).IsGreaterThanOrEqualTo(0d);
    }

    /// <summary>Checks the result at the left side of a positional break.</summary>
    [Test]
    public async Task Should_preserve_the_knot_side_at_the_minimizing_point()
    {
        var curve = BSplineCurve.FromControlNet(1, [new(-2, 0, 0), default, new(5, 0, 0), new(7, 0, 0)], [0, 0, .5, .5, 1, 1]);
        var hit = curve.FindClosestPointToRay(new(0, 1, 2), new(0, 0, -1))!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(.5).Within(2e-13);
        await Assert.That(hit.Side).IsEqualTo(SplineKnotSide.Left);
        await Assert.That(hit.Point).IsEqualTo(default(Point3d));
        await Assert.That(hit.Distance).IsEqualTo(1d).Within(2e-13);
    }

    /// <summary>Checks that an exact topological edge uses its authored parameter interval.</summary>
    [Test]
    public async Task Should_query_the_stored_edge_with_its_trimmed_parameter()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 3, 4, 5);
        var id = new BrepEdgeId(0);
        var edge = box.GetEdge(id);
        var t = edge.Interval.Evaluate(.3);
        var p = edge.Curve.Evaluate(t);
        var tangent = edge.Curve.EvaluateJet(t, SplineKnotSide.Right).FirstDerivative;
        var ray = tangent.Cross(new(1, 1, 1));
        var origin = p.Along(ray, -2);
        var hit = box.FindClosestEdgePointToRay(id, origin, ray)!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(t).Within(2e-10);
        await Assert.That(hit.Distance).IsLessThan(2e-10);
    }

    /// <summary>Checks argument rejection against the pinned query.</summary>
    [Test]
    public async Task Should_reject_a_zero_direction_or_tolerance()
    {
        var native = (await CurvatureSampleReference.Read())["curve-ray-invalid"];
        var segment = new LineSegment3d(default, new(1, 0, 0));
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(native[1]).IsEqualTo(1d);
        await Assert.That(() => segment.FindClosestPointToRay(default, default)).Throws<ArgumentException>();
        await Assert.That(() => segment.FindClosestPointToRay(default, new(0, 0, 1), 0)).Throws<ArgumentOutOfRangeException>();
    }

    private static Point3d ReadPoint(double[] row, int offset) => new(row[offset], row[offset + 1], row[offset + 2]);
}
