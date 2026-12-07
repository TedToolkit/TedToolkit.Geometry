using System.Collections.Immutable;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableCurveRayTests
{
    /// <summary>Compares the portable API against saved native Kernel observations for the same curve and range.</summary>
    [Test]
    [Arguments("forward")]
    [Arguments("away")]
    [Arguments("cubic")]
    public async Task Should_match_the_archived_points_for_a_forward_ray(string scenario)
    {
        var native = (await CurvatureSampleReference.Read())[$"curve-ray-{scenario}"];
        CurveRecord curve = scenario == "cubic"
            ? new SplineCurveRecord(3, [default, new(1, 2, 0), new(2, -.5, 0), new(3, 1, 0)], [0, 0, 0, 0, 1, 1, 1, 1], [])
            : new SegmentRecord(default, new(1, 0, 0));
        var result = CurveOperations.FindClosestPointToRay(curve, ReadPoint(native, 2), ReadPoint(native, 5));
        await Assert.That(result.HasValue).IsTrue();
        var hit = result!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(native[0]).Within(2e-6);
        await Assert.That(hit.Distance).IsEqualTo(native[1]).Within(2e-7);
        await Assert.That(Distance(hit.Point, ReadPoint(native, 8))).IsLessThan(2e-6);
        await Assert.That(Distance(hit.PointOnRay, ReadPoint(native, 11))).IsLessThan(2e-6);
    }

    /// <summary>Checks the native Ops full-circle pick and the same parameter contract on an ellipse.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_find_the_full_conic_in_radians(bool elliptic)
    {
        const double angle = Math.PI / 3;
        var yRadius = elliptic ? 6d : 10d;
        CurveRecord curve = elliptic
            ? new EllipseRecord(default, new(1, 0, 0), new(0, 1, 0), 10, yRadius)
            : new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 10);
        var expected = new Coordinate3(5, yRadius * Math.Sqrt(3) / 2, 0);
        var look = new Coordinate3(-.2, .4, -1);
        var origin = new Coordinate3(expected.X - 50 * look.X, expected.Y - 50 * look.Y, 50);

        var result = CurveOperations.FindClosestPointToRay(curve, origin, look, 1e-6);
        await Assert.That(result.HasValue).IsTrue();
        var hit = result!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(angle).Within(2e-6);
        await Assert.That(Distance(hit.Point, expected)).IsLessThan(1e-6);
        await Assert.That(Distance(hit.PointOnRay, expected)).IsLessThan(1e-6);
        await Assert.That(hit.Distance).IsLessThan(1e-6);
    }

    /// <summary>Checks normalized segment parameters and the finite endpoint for a ray pointing away.</summary>
    [Test]
    [Arguments(5d, .5)]
    [Arguments(15d, 1d)]
    public async Task Should_search_the_segment_without_extending_it(double originX, double parameter)
    {
        var line = new SegmentRecord(default, new(10, 0, 0));
        var origin = new Coordinate3(originX, 3, 0);
        var expected = new Coordinate3(10 * parameter, 0, 0);
        var result = CurveOperations.FindClosestPointToRay(line, origin, new(0, 1, 0));
        await Assert.That(result.HasValue).IsTrue();
        var hit = result!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(parameter).Within(1e-9);
        await Assert.That(Distance(hit.Point, expected)).IsLessThan(1e-9);
        await Assert.That(hit.PointOnRay).IsEqualTo(origin);
        await Assert.That(hit.Distance).IsEqualTo(Distance(expected, origin)).Within(1e-9);
    }

    [Test]
    public async Task Should_return_the_parameter_in_the_authored_spline_knots()
    {
        var spline = new SplineCurveRecord(1, [default, new(10, 0, 0)], [2, 2, 5, 5], []);
        var result = CurveOperations.FindClosestPointToRay(spline, new(7.5, 1, 4), new(0, 0, -2));
        await Assert.That(result.HasValue).IsTrue();
        var hit = result!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(4.25).Within(1e-9);
        await Assert.That(hit.Distance).IsEqualTo(1d).Within(1e-9);
    }

    [Test]
    [Arguments(1d)]
    [Arguments(1e-12)]
    public async Task Should_return_the_natural_polyline_parameter(double directionLength)
    {
        var curve = new PolylineRecord([default, new(10, 0, 0), new(10, 0, 10)]);
        var origin = new Coordinate3(10, 3, 6);
        var result = CurveOperations.FindClosestPointToRay(curve, origin, new(0, directionLength, 0));
        await Assert.That(result.HasValue).IsTrue();
        var hit = result!.Value;
        await Assert.That(hit.Parameter).IsEqualTo(1.6).Within(1e-9);
        await Assert.That(Distance(hit.Point, new(10, 0, 6))).IsLessThan(1e-9);
        await Assert.That(hit.PointOnRay).IsEqualTo(origin);
        await Assert.That(hit.Distance).IsEqualTo(3d).Within(1e-9);
    }

    /// <summary>Checks invalid rays and degenerate curve records at the portable entry point.</summary>
    [Test]
    public async Task Should_refuse_invalid_rays_and_collapsed_curves()
    {
        var native = (await CurvatureSampleReference.Read())["curve-ray-invalid"];
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(native[1]).IsEqualTo(1d);
        var line = new SegmentRecord(default, new(10, 0, 0));
        var look = new Coordinate3(0, 0, 1);
        Action zeroDirection = () => CurveOperations.FindClosestPointToRay(line, default, default);
        Action nearZeroDirection = () => CurveOperations.FindClosestPointToRay(line, default, new(0, 0, 1e-13));
        Action badDirection = () => CurveOperations.FindClosestPointToRay(line, default, new(double.NaN, 1, 0));
        Action excessiveDirection = () => CurveOperations.FindClosestPointToRay(line, default, new(1e9 + 1, 0, 0));
        Action badOrigin = () => CurveOperations.FindClosestPointToRay(line, new(double.PositiveInfinity, 0, 0), look);
        Action excessiveOrigin = () => CurveOperations.FindClosestPointToRay(line, new(1e9 + 1, 0, 0), look);
        Action badTolerance = () => CurveOperations.FindClosestPointToRay(line, default, look, 0);
        Action collapsedLine = () => CurveOperations.FindClosestPointToRay(line with { End = default }, default, look);
        var polyline = new PolylineRecord([default, default, new(1, 0, 0)]);
        Action collapsedPolyline = () => CurveOperations.FindClosestPointToRay(polyline, default, look);
        Action collapsedCircle = () => CurveOperations.FindClosestPointToRay(
            new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 0), default, look);
        await Assert.That(zeroDirection).Throws<ArgumentException>();
        await Assert.That(nearZeroDirection).Throws<ArgumentException>().WithMessageMatching("*no usable length*");
        await Assert.That(badDirection).Throws<ArgumentException>();
        await Assert.That(excessiveDirection).Throws<ArgumentException>();
        await Assert.That(badOrigin).Throws<ArgumentException>();
        await Assert.That(excessiveOrigin).Throws<ArgumentException>();
        await Assert.That(badTolerance).Throws<ArgumentOutOfRangeException>();
        await Assert.That(collapsedLine).Throws<ArgumentException>();
        await Assert.That(collapsedPolyline).Throws<ArgumentException>();
        await Assert.That(collapsedCircle).Throws<ArgumentException>();
    }

    /// <summary>Checks that circle admission excludes the native constructor's lower endpoint.</summary>
    [Test]
    public async Task Should_refuse_the_circle_radius_at_the_canonical_minimum()
    {
        const double minimumRadius = 1e-12;
        var circle = new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), minimumRadius);
        var look = new Coordinate3(0, 0, 1);

        Action find = () => CurveOperations.FindClosestPointToRay(circle, new(minimumRadius, 0, 0), look);
        await Assert.That(find).Throws<ArgumentException>().WithMessageMatching("*canonical circle radius*");

        var nextRadius = Math.BitIncrement(minimumRadius);
        _ = CurveOperations.FindClosestPointToRay(circle with { Radius = nextRadius }, new(nextRadius, 0, 0), look);
    }

    /// <summary>Checks that each ellipse semiaxis can equal the portable record's lower endpoint.</summary>
    [Test]
    [Arguments(1e-12, 1d)]
    [Arguments(1d, 1e-12)]
    public void Should_admit_either_ellipse_semiaxis_at_the_record_minimum(double xRadius, double yRadius)
    {
        var ellipse = new EllipseRecord(default, new(1, 0, 0), new(0, 1, 0), xRadius, yRadius);
        var origin = xRadius > yRadius ? new Coordinate3(xRadius, 0, 0) : new(0, yRadius, 0);

        _ = CurveOperations.FindClosestPointToRay(ellipse, origin, new(0, 0, 1));
    }

    [Test]
    [Arguments(-1d)]
    [Arguments(1e-13)]
    public async Task Should_refuse_weights_below_the_native_rational_minimum(double weight)
    {
        var curve = new HomogeneousSplineCurveRecord(1, [new(default, weight), new(new(1, 0, 0), 1)], [0, 0, 1, 1]);
        Action find = () => CurveOperations.FindClosestPointToRay(curve, default, new(0, 0, 1));
        await Assert.That(find).Throws<ArgumentException>().WithMessageMatching("*rational weight*");
    }

    [Test]
    public async Task Should_refuse_an_excessive_spline_degree_or_coefficient()
    {
        var controls = Enumerable.Range(0, 18).Select(i => new Coordinate3(i, 0, 0)).ToImmutableArray();
        var knots = Enumerable.Repeat(0d, 18).Concat(Enumerable.Repeat(1d, 18)).ToImmutableArray();
        var highDegree = new SplineCurveRecord(17, controls, knots, []);
        var weighted = new SplineCurveRecord(1, [default, new(1e12, 0, 0)], [0, 0, 1, 1], [1, 2]);
        var unweighted = weighted with { Controls = [default, new(1e12 + 1, 0, 0)], Weights = [] };
        Action high = () => CurveOperations.FindClosestPointToRay(highDegree, default, new(0, 0, 1));
        Action numerator = () => CurveOperations.FindClosestPointToRay(weighted, default, new(0, 0, 1));
        Action point = () => CurveOperations.FindClosestPointToRay(unweighted, default, new(0, 0, 1));
        await Assert.That(high).Throws<ArgumentException>().WithMessageMatching("*spline degree*");
        await Assert.That(numerator).Throws<ArgumentException>().WithMessageMatching("*point or numerator*");
        await Assert.That(point).Throws<ArgumentException>().WithMessageMatching("*point or numerator*");
    }

    [Test]
    public async Task Should_admit_equivalent_rational_controls_with_large_Cartesian_coordinates()
    {
        const double x = 1e12 + 1;
        const double height = 1e6;
        const double weight = .5;
        var cartesian = new SplineCurveRecord(1, [new(x, 0, 0), new(x, height, 0)], [0, 0, 1, 1], [weight, weight]);
        var homogeneous = new HomogeneousSplineCurveRecord(1,
            [new(new(x * weight, 0, 0), weight), new(new(x * weight, height * weight, 0), weight)], [0, 0, 1, 1]);
        var origin = new Coordinate3(1e9, 0, 0);
        var direction = new Coordinate3(1, 0, 0);

        var result = CurveOperations.FindClosestPointToRay(cartesian, origin, direction, .01);
        var equivalent = CurveOperations.FindClosestPointToRay(homogeneous, origin, direction, .01);

        await Assert.That(result.HasValue).IsTrue();
        await Assert.That(result).IsEqualTo(equivalent);
    }

    [Test]
    public async Task Should_refuse_an_excessive_knot_multiplicity_or_a_nonorthonormal_frame()
    {
        var spline = new SplineCurveRecord(1, [default, new(1, 0, 0), new(2, 0, 0), new(3, 0, 0), new(4, 0, 0)],
            [0, 0, .5, .5, .5, 1, 1], []);
        var circle = new CircleRecord(default, new(1 + 1e-10, 0, 0), new(0, 1, 0), 1);
        Action excess = () => CurveOperations.FindClosestPointToRay(spline, default, new(0, 0, 1));
        Action frame = () => CurveOperations.FindClosestPointToRay(circle, default, new(0, 0, 1));
        await Assert.That(excess).Throws<ArgumentException>().WithMessageMatching("*knot has multiplicity*");
        await Assert.That(frame).Throws<ArgumentException>().WithMessageMatching("*axes must be unit and perpendicular*");
    }

    private static Coordinate3 ReadPoint(double[] row, int offset) => new(row[offset], row[offset + 1], row[offset + 2]);

    private static double Distance(Coordinate3 a, Coordinate3 b) =>
        new Point3d(a.X, a.Y, a.Z).OffsetFrom(new(b.X, b.Y, b.Z)).Length;
}
