namespace TedToolkit.Geometry.Tests;

internal sealed class CircularArcSimpleOffsetTests
{
    private static readonly Frame3d Placement = Frame3d.TryCreate(new(1, 2, 3), new(0, 1, 0), new(0, 0, 1), out var frame)
        ? frame : throw new InvalidOperationException("The native circle axes must define a frame.");

    /// <summary>Replays the two nondegenerate offsets of the native placed half circle.</summary>
    [Test]
    [Arguments(1d, .25, 1.25)]
    [Arguments(-2d, -.75, 1.75)]
    public async Task Should_preserve_the_angular_interval_and_apply_the_native_normal_sense(double normalX, double distance,
        double radius)
    {
        // curve.ellipse_p1/upstream.json: edge_offset_circle_cases.
        var input = HalfCircle();
        var result = CurveOffsets.CreateSimple(input, new(normalX, 0, 0), distance, 1e-6);
        await Assert.That(result.Curve is CircularArc3d).IsTrue();
        var arc = (CircularArc3d)result.Curve;

        await Assert.That(arc.Circle.Frame).IsEqualTo(Placement);
        await Assert.That(arc.Circle.Radius).IsEqualTo(radius);
        await Assert.That(arc.StartAngleRadians).IsEqualTo(0);
        await Assert.That(arc.EndAngleRadians).IsEqualTo(Math.PI);
        await Assert.That(result.MaximumSampledDeviation).IsEqualTo(0);
        await Assert.That(result.Curve.Evaluate(0)).IsEqualTo(new Point3d(1, 2 + radius, 3));
        await Assert.That(result.Curve.Evaluate(Math.PI / 2)).IsEqualTo(new Point3d(1, 2, 3 + radius));
        await Assert.That(result.Curve.Evaluate(Math.PI)).IsEqualTo(new Point3d(1, 2 - radius, 3));
    }

    [Test]
    public async Task Should_route_a_bounded_circle_through_the_inferred_normal_entry()
    {
        var input = new CircularArc3d(HalfCircle().Circle, -.25, 1.5);
        var inferred = CurveOffsets.CreateSimple(input, .25, 1e-6);
        var explicitNormal = CurveOffsets.CreateSimple(input, Placement.ZAxis, .25, 1e-6);

        await Assert.That(inferred.Curve).IsEqualTo(explicitNormal.Curve);
        await Assert.That(inferred.MaximumSampledDeviation).IsEqualTo(0);
        await Assert.That(((CircularArc3d)inferred.Curve).StartAngleRadians).IsEqualTo(-.25);
        await Assert.That(((CircularArc3d)inferred.Curve).EndAngleRadians).IsEqualTo(1.5);
    }

    /// <summary>Uses the native canonical point spline for the exact zero and slightly negative radius rows.</summary>
    [Test]
    [Arguments(-1d, 1e-6)]
    [Arguments(-1.0000001, .001)]
    public async Task Should_collapse_the_arc_to_the_native_constant_spline(double distance, double tolerance)
    {
        var result = CurveOffsets.CreateSimple(HalfCircle(), Placement.ZAxis, distance, tolerance);
        await Assert.That(result.Curve is BSplineCurve).IsTrue();
        var point = (BSplineCurve)result.Curve;

        await Assert.That(point.Degree).IsEqualTo(1);
        await Assert.That(point.Knots.SequenceEqual([0d, 0, 1, 1])).IsTrue();
        await Assert.That(point.ControlPoints.SequenceEqual([Placement.Origin, Placement.Origin])).IsTrue();
        await Assert.That(point.Evaluate(.5)).IsEqualTo(Placement.Origin);
        await Assert.That(result.MaximumSampledDeviation).IsEqualTo(0);
    }

    [Test]
    public async Task Should_reject_the_native_negative_radius_and_an_oblique_exact_request()
    {
        var input = HalfCircle();
        await Assert.That(() => CurveOffsets.CreateSimple(input, Placement.ZAxis, -1.5, .001)).Throws<InvalidOperationException>();
        await Assert.That(() => CurveOffsets.CreateSimple(input, new(1, .25, 0), .25, .001)).Throws<NotSupportedException>();
    }

    private static CircularArc3d HalfCircle() => new(new Circle3d(Placement, 1), 0, Math.PI);
}
