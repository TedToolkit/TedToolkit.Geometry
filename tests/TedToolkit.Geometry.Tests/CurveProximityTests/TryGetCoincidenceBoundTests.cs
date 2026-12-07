// Adapts the coincidence certificates in solidcore/src/boolean/api_brep.rs.

namespace TedToolkit.Geometry.Tests.CurveProximityTests;

internal sealed class TryGetCoincidenceBoundTests
{
    [Test]
    public async Task Should_take_the_tighter_line_endpoint_pairing()
    {
        var range = new ParameterInterval(0, 1);
        var first = new LineSegment3d(new(1, 2, 3), new(11, 2, 3));
        var reversed = new Line3d(new(11, 2, 3), new(-5, 0, 0));
        var displaced = new LineSegment3d(new(1, 2, 3), new(11, 2 + 3e-6, 3));
        await Assert.That(CurveProximity.TryGetCoincidenceBound(first, range, reversed, new(0, 2), out var same)).IsTrue();
        await Assert.That(same).IsLessThanOrEqualTo(1e-13);
        await Assert.That(CurveProximity.TryGetCoincidenceBound(first, range, displaced, range, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(displaced.End.Y - first.End.Y);
        await Assert.That(bound).IsLessThanOrEqualTo(3e-6 + 1e-13);
        var invalid = new LineSegment3d(new(double.NaN, 2, 3), new(11, 2, 3));
        await Assert.That(CurveProximity.TryGetCoincidenceBound(first, range, invalid, range, out _)).IsFalse();
    }

    [Test]
    public async Task Should_detect_a_spline_bump_between_the_sample_parameters()
    {
        double[] knots = [0, 0, 0, 0, .0625, .125, .1875, .25, .5, .75, 1, 1, 1, 1];
        var controls = Enumerable.Range(0, knots.Length - 4)
            .Select(i => new Point3d(10 * (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3, 0, 0)).ToArray();
        var first = new BSplineCurve(3, controls, knots);
        controls[1] = controls[1] with { Y = 1e-4 };
        var second = new BSplineCurve(3, controls, knots);
        foreach (var parameter in new[] { .25, .5, .75 })
            await Assert.That(second.Evaluate(parameter)).IsEqualTo(first.Evaluate(parameter));

        var range = new ParameterInterval(0, 1);
        await Assert.That(CurveProximity.TryGetCoincidenceBound(first, range, second, range, out var bound)).IsTrue();
        var visible = second.Evaluate(1d / 32).Y;
        await Assert.That(visible).IsGreaterThan(1e-6);
        await Assert.That(bound).IsGreaterThanOrEqualTo(visible);
        await Assert.That(CurveProximity.TryGetCoincidenceBound(first, new(0, .4), second, new(.4, 1), out _)).IsFalse();
    }

    [Test]
    public async Task Should_bound_a_native_style_raised_cubic_against_a_conic_with_different_parameters()
    {
        const double radius = 1.15;
        const double rise = 1e-6;
        var range = new ParameterInterval(0, Math.PI / 2);
        var arc = new CircularArc3d(new Circle3d(Frame3d.Identity, radius), range.Min, range.Max);
        var spline = MakeCubic(0, rise).Reverse().Reparameterize(new(7, 11));
        var splineRange = new ParameterInterval(7, 11);
        var sampled = 0d;
        for (var i = 0; i <= 2000; i++)
        {
            var point = spline.Evaluate(splineRange.Evaluate(i / 2000d));
            sampled = Math.Max(sampled, double.Hypot(double.Hypot(point.X, point.Y) - radius, point.Z));
        }

        await Assert.That(CurveProximity.TryGetCoincidenceBound(arc, range, spline, splineRange, out var a)).IsTrue();
        await Assert.That(CurveProximity.TryGetCoincidenceBound(spline, splineRange, arc, range, out var b)).IsTrue();
        await Assert.That(Math.Min(a, b)).IsGreaterThanOrEqualTo(sampled);
        await Assert.That(Math.Max(a, b)).IsLessThanOrEqualTo(3 * sampled);

        var opposite = MakeCubic(Math.PI, 0);
        await Assert.That(CurveProximity.TryGetCoincidenceBound(arc, range, opposite, new(0, 2), out _)).IsFalse();
        var circle = new Circle3d(Frame3d.Identity, radius);
        await Assert.That(CurveProximity.TryGetCoincidenceBound(circle, new(0, Math.PI), spline, splineRange, out _)).IsFalse();

        static BSplineCurve MakeCubic(double shift, double height)
        {
            var handle = 4d / 3 * Math.Tan(Math.PI / 16);
            var points = new List<Point3d>(7);
            for (var i = 0; i < 2; i++)
            {
                var (aSin, aCos) = Math.SinCos(shift + i * Math.PI / 4);
                var (bSin, bCos) = Math.SinCos(shift + (i + 1) * Math.PI / 4);
                if (i == 0)
                    points.Add(new(radius * aCos, radius * aSin, height));
                points.Add(new(radius * (aCos - handle * aSin), radius * (aSin + handle * aCos), height));
                points.Add(new(radius * (bCos + handle * bSin), radius * (bSin - handle * bCos), height));
                points.Add(new(radius * bCos, radius * bSin, height));
            }
            return new(3, points.ToArray(), [0, 0, 0, 0, 1, 1, 1, 2, 2, 2, 2]);
        }
    }

    [Test]
    public async Task Should_certify_a_reversed_elliptical_arc_in_its_fraction_parameter()
    {
        var circle = new Circle3d(Frame3d.Identity, 3);
        var ellipse = new Ellipse3d(Frame3d.Identity, 3, 3.000001);
        var reversed = new EllipticalArc3d(ellipse, Math.PI / 2, -Math.PI / 2);
        var angularRange = new ParameterInterval(0, Math.PI / 2);
        var fractions = new ParameterInterval(0, 1);
        await Assert.That(CurveProximity.TryGetCoincidenceBound(circle, angularRange, reversed, fractions, out var bound)).IsTrue();
        await Assert.That(bound).IsGreaterThanOrEqualTo(ellipse.YRadius - circle.Radius);
        await Assert.That(bound).IsLessThan(1.001e-6);

        var half = new EllipticalArc3d(ellipse, Math.PI / 2, -Math.PI);
        await Assert.That(CurveProximity.TryGetCoincidenceBound(circle, angularRange, half, fractions, out _)).IsFalse();
    }
}
