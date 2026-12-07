namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class CircularDeviationTests
{
    [Test]
    [Arguments(0, 0)]
    [Arguments(.001, 0)]
    [Arguments(.000003, .000004)]
    [Arguments(-.00001, .00001)]
    public async Task Should_bound_concentric_quarter_arcs_even_with_different_parameterizations(double radial, double height)
    {
        const double radius = 1.15;
        if (!Frame3d.TryCreate(new(4, 248, 7), new(1, 0, 0), new(0, 1, 0), out var frame) ||
            !Frame3d.TryCreate(frame.Origin.Along(frame.ZAxis, height), frame.XAxis, frame.YAxis, out var raised))
            throw new InvalidOperationException("The test circles require two valid frames.");
        var reference = new Circle3d(frame, radius);
        var (a, domain) = Arc(reference, 0, Math.PI / 2);
        var (original, originalDomain) = Arc(new(raised, radius + radial), 0, Math.PI / 2);
        var b = original.Extract(originalDomain).Reverse().Reparameterize(new(7, 24));

        await Assert.That(a.TryGetCircularHausdorffBound(b, domain, new(7, 24), reference, out var maximum)).IsTrue();
        await Assert.That(b.TryGetCircularHausdorffBound(a, new(7, 24), domain, reference, out var reversed)).IsTrue();
        var expected = double.Hypot(radial, height);
        await Assert.That(Math.Min(maximum, reversed)).IsGreaterThanOrEqualTo(expected);
        await Assert.That(Math.Max(maximum, reversed)).IsLessThan(expected + 2e-9);
    }

    [Test]
    [Arguments(.00001)]
    [Arguments(.1)]
    public async Task Should_bound_rotated_arcs_by_their_end_chord(double angle)
    {
        var circle = new Circle3d(Frame3d.Identity, 1.15);
        var (a, first) = Arc(circle, 0, Math.PI / 2);
        var (b, second) = Arc(circle, angle, Math.PI / 2 + angle);
        await Assert.That(a.TryGetCircularHausdorffBound(b, first, second, circle, out var maximum)).IsTrue();
        var expected = 2 * circle.Radius * Math.Sin(angle / 2);
        await Assert.That(maximum).IsGreaterThanOrEqualTo(expected);
        await Assert.That(maximum).IsLessThan(expected + 1e-10);
    }

    [Test]
    public async Task Should_enclose_a_polynomial_quarter_circle_approximation()
    {
        var circle = new Circle3d(Frame3d.Identity, 1);
        var (arc, range) = Arc(circle, 0, Math.PI / 2);
        var tangent = 4d / 3 * Math.Tan(Math.PI / 8);
        var cubic = new BSplineCurve(3, [new(1, 0, 0), new(1, tangent, 0), new(tangent, 1, 0), new(0, 1, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        await Assert.That(arc.TryGetCircularHausdorffBound(cubic, range, new(0, 1), circle, out var maximum)).IsTrue();
        var sampled = 0d;
        for (var i = 0; i <= 1000; i++)
        {
            var point = cubic.Evaluate(i / 1000d);
            sampled = Math.Max(sampled, Math.Abs(double.Hypot(point.X, point.Y) - 1));
        }
        await Assert.That(sampled).IsGreaterThan(.0002);
        await Assert.That(maximum).IsGreaterThanOrEqualTo(sampled);
        await Assert.That(maximum).IsLessThanOrEqualTo(sampled * 1.01);
    }

    [Test]
    public async Task Should_find_a_close_circular_run_in_the_existing_proximity_query()
    {
        var circle = new Circle3d(Frame3d.Identity, 1.15);
        var (spline, range) = Arc(new(Frame3d.Identity, 1.15 + 4e-9), 0, Math.PI / 2);
        var second = spline.Extract(range).Reverse().Reparameterize(new(8, 12));
        var quarter = new ParameterInterval(0, Math.PI / 2);
        var reversed = new ParameterInterval(8, 12);

        await Assert.That(CurveProximity.TryProveWithinDistance(circle, quarter, second, reversed, 1e-8)).IsTrue();
        await Assert.That(CurveProximity.TryProveWithinDistance(second, reversed, circle, quarter, 1e-8)).IsTrue();
        var overlap = CurveProximity.FindOverlap(circle, quarter, second, reversed, 1e-8);
        await Assert.That(overlap.Status).IsEqualTo(CurveOverlapStatus.Proved);
        await Assert.That(overlap.Run!.Value.SameDirection).IsFalse();
        await Assert.That(CurveProximity.FindOverlap(circle, quarter, second, reversed, 1e-9).Status)
            .IsNotEqualTo(CurveOverlapStatus.Proved);
    }

    [Test]
    public async Task Should_refuse_curves_through_the_axis_and_arcs_without_a_shared_half_turn()
    {
        var circle = new Circle3d(Frame3d.Identity, 1);
        var (a, quarter) = Arc(circle, 0, Math.PI / 2);
        var (b, half) = Arc(circle, 0, Math.PI);
        var (opposite, oppositeQuarter) = Arc(circle, Math.PI, 1.5 * Math.PI);
        var across = new BSplineCurve(1, [new(1, 0, 0), default, new(0, 1, 0)], [0, 0, .5, 1, 1]);
        await Assert.That(a.TryGetCircularHausdorffBound(b, quarter, half, circle, out _)).IsFalse();
        await Assert.That(a.TryGetCircularHausdorffBound(opposite, quarter, oppositeQuarter, circle, out _)).IsFalse();
        await Assert.That(a.TryGetCircularHausdorffBound(across, quarter, new(0, 1), circle, out _)).IsFalse();
        await Assert.That(() => a.TryGetCircularHausdorffBound(a, new(0, 0), quarter, circle, out _))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static (BSplineCurve Curve, ParameterInterval Interval) Arc(Circle3d circle, double start, double end)
    {
        var (form, interval) = ConicSplineForm.Create(circle, start, end);
        return form.TryToBSplineCurve(out var curve)
            ? (curve, interval)
            : throw new InvalidOperationException("The test arc does not have a finite positive-weight form.");
    }
}
