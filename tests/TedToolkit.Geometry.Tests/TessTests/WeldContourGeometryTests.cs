using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;
using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class WeldContourGeometryTests
{
    private const double Tolerance = 1e-12;

    /// <summary>Checks the native chord lift, arc endpoints, signed sweep and bulge for either handedness.</summary>
    [Test]
    [Arguments(1d, 0d, 0d, 1d)]
    [Arguments(1d, 0d, 0d, -1d)]
    [Arguments(1d, -1d, 1d, 1d)]
    [Arguments(1d, 1d, 1d, -1d)]
    [Arguments(3d, 4d, -4d, 3d)]
    public async Task Should_keep_one_directed_chord_for_all_three_finishes(double tx, double ty, double ox, double oy)
    {
        // solidcore/src/weld_symbol/tests.rs::{flush_mark_is_the_chord_centred_off_the_face,arcs_end_where_the_flush_line_ends,convex_bulges_outward_and_concave_inward}.
        const double size = 4;
        const double radius = 6;
        var point = new Point2d(.5, -2);
        var tangent = new Vector2d(tx, ty);
        var outward = new Vector2d(ox, oy);
        var t = new Vector2d(tx / double.Hypot(tx, ty), ty / double.Hypot(tx, ty));
        var n = new Vector2d(ox / double.Hypot(ox, oy), oy / double.Hypot(ox, oy));
        var sagitta = radius * (1 - Math.Sqrt(3) / 2);
        var midpoint = point.Along(n, size / 2 + sagitta);
        var line = (ProfileLine)WeldContourGeometry.CreateContourMark(point, tangent, outward, size, WeldContour.Flush);

        await AssertNear(line.Start, midpoint.Along(t, -radius / 2));
        await AssertNear(line.End, midpoint.Along(t, radius / 2));
        await Assert.That(line.Start.DistanceTo(line.End)).IsEqualTo(radius).Within(Tolerance);
        foreach (var (contour, side) in new[] { (WeldContour.Convex, 1d), (WeldContour.Concave, -1d) })
        {
            var arc = (ProfileArc)WeldContourGeometry.CreateContourMark(point, tangent, outward, size, contour);
            await Assert.That(arc.Radius).IsEqualTo(radius);
            await Assert.That(arc.SweepRadians).IsEqualTo(-Math.Sign(t.Cross(n)) * side * (Math.PI / 3));
            await AssertNear(arc.Start, line.Start);
            await AssertNear(arc.End, line.End);
            await Assert.That(arc.Evaluate(.5).OffsetFrom(midpoint).Dot(n)).IsEqualTo(side * sagitta).Within(Tolerance);
        }
    }

    /// <summary>Preserves the native tilt and reverses the same circular locus when the tangent reverses.</summary>
    [Test]
    public async Task Should_carry_the_tangent_angle_and_reverse_traversal()
    {
        var t = new Vector2d(1, -1);
        var n = new Vector2d(1, 1);
        var direct = (ProfileArc)WeldContourGeometry.CreateContourMark(default, t, n, 4, WeldContour.Convex);
        var reverse = (ProfileArc)WeldContourGeometry.CreateContourMark(default, new(-1, 1), n, 4, WeldContour.Convex);

        await Assert.That(direct.StartAngleRadians).IsEqualTo(2 * Math.PI / 3 - Math.PI / 4).Within(Tolerance);
        await Assert.That(reverse.SweepRadians).IsEqualTo(-direct.SweepRadians);
        await AssertNear(reverse.Center, direct.Center);
        await AssertNear(reverse.Start, direct.End);
        await AssertNear(reverse.End, direct.Start);
        await AssertNear(reverse.Evaluate(.23), direct.Evaluate(.77));
    }

    /// <summary>Normalizes large directions independently and scales the contour dimensions with the input size.</summary>
    [Test]
    public async Task Should_ignore_direction_magnitude_and_scale_the_mark()
    {
        const double scale = 1.4e308;
        var face = new Point2d(1, -2);
        foreach (var contour in new[] { WeldContour.Flush, WeldContour.Convex, WeldContour.Concave })
        {
            var standard = WeldContourGeometry.CreateContourMark(face, new(1, -1), new(1, 1), 2, contour);
            var magnified = WeldContourGeometry.CreateContourMark(face, new(scale, -scale), new(scale / 2, scale / 2), 6, contour);
            foreach (var fraction in new[] { 0d, .37, 1d })
                await AssertNear(magnified.Evaluate(fraction), face.Along(standard.Evaluate(fraction).OffsetFrom(face), 3));
        }
    }

    /// <summary>Transports the same analytic segment through the record facade and a polymorphic JSON round trip.</summary>
    [Test]
    [Arguments(WeldContour.Flush)]
    [Arguments(WeldContour.Convex)]
    [Arguments(WeldContour.Concave)]
    public async Task Should_emit_the_native_facade_shape_without_sampling_it(WeldContour contour)
    {
        // solidcore-tess/src/weld_symbol.rs::tests::matches_the_kernel_function.
        var d = 1 / Math.Sqrt(2);
        var segment = WeldContourGeometry.CreateContourMark(new(.5, .5), new(d, -d), new(d, d), 3, contour);
        var portable = PortableWeldContourGeometry.CreateContourMark(new(.5, .5), new(d, -d), new(d, d), 3, contour);
        var exchanged = JsonSerializer.Deserialize<ProfileSegmentRecord>(JsonSerializer.Serialize(portable));

        await Assert.That(portable).IsEqualTo(PlanarProfileConverter.ToRecord(segment));
        await Assert.That(exchanged).IsEqualTo(portable);
        await Assert.That(portable is ProfileLineRecord).IsEqualTo(contour == WeldContour.Flush);
        await Assert.That(portable is ProfileArcRecord).IsEqualTo(contour != WeldContour.Flush);
    }

    /// <summary>Returns the altitude of the equilateral V from its opening width in the same units.</summary>
    [Test]
    [Arguments(1e-6)]
    [Arguments(1d)]
    [Arguments(5d)]
    [Arguments(123.4)]
    [Arguments(double.MaxValue)]
    public async Task Should_measure_a_sixty_degree_groove(double width)
    {
        var height = WeldContourGeometry.GetVGrooveHeight(width);

        await Assert.That(double.IsFinite(height)).IsTrue();
        var unitSide = double.Hypot(height / width, .5);
        await Assert.That(unitSide).IsEqualTo(1d).Within(Tolerance);
        await Assert.That(PortableWeldContourGeometry.GetVGrooveHeight(width)).IsEqualTo(height);
    }

    /// <summary>Uses the native minimum direction length and dimensionless angular tolerance.</summary>
    [Test]
    public async Task Should_use_the_closed_perpendicular_tolerance_and_open_direction_length_limit()
    {
        await Assert.That(() => WeldContourGeometry.CreateContourMark(default, new(1e-9, 0), new(0, 1), 1, WeldContour.Flush))
            .Throws<ArgumentException>();
        await Assert.That(WeldContourGeometry.CreateContourMark(default, new(Math.BitIncrement(1e-9), 0), new(0, 1), 1, WeldContour.Flush)
            is ProfileLine).IsTrue();
        await Assert.That(WeldContourGeometry.CreateContourMark(default, new(1, 0), new(1e-9, 1), 1, WeldContour.Convex)
            is ProfileArc).IsTrue();
        await Assert.That(() => WeldContourGeometry.CreateContourMark(default, new(1, 0), new(2e-9, 1), 1, WeldContour.Convex))
            .Throws<ArgumentException>();
    }

    /// <summary>Refuses hostile point, direction, size and contour data at the planar facade.</summary>
    [Test]
    public async Task Should_refuse_invalid_inputs_at_the_portable_boundary()
    {
        var t = new Coordinate2(1, 0);
        var n = new Coordinate2(0, 1);
        foreach (var size in new[] { 0d, -1d, double.NaN, double.PositiveInfinity, double.NegativeInfinity })
        {
            await Assert.That(() => PortableWeldContourGeometry.CreateContourMark(default, t, n, size, WeldContour.Flush))
                .Throws<ArgumentOutOfRangeException>();
            await Assert.That(() => PortableWeldContourGeometry.GetVGrooveHeight(size)).Throws<ArgumentOutOfRangeException>();
        }
        foreach (var (face, tangent, outward) in new (Coordinate2, Coordinate2, Coordinate2)[]
                 {
                     (new(double.NaN, 0), t, n), (default, new(double.NaN, 0), n), (default, t, new(0, double.PositiveInfinity)),
                     (default, default, n), (default, t, default), (default, t, t), (default, t, new(.6, .8)),
                 })
        {
            await Assert.That(() => PortableWeldContourGeometry.CreateContourMark(face, tangent, outward, 1, WeldContour.Concave))
                .Throws<ArgumentException>();
        }
        await Assert.That(() => PortableWeldContourGeometry.CreateContourMark(default, t, n, 1, (WeldContour)99))
            .Throws<ArgumentOutOfRangeException>();
    }

    /// <summary>Refuses collapsed chords, overflowing radii and arcs whose interior is outside the finite plane.</summary>
    [Test]
    public async Task Should_refuse_unrepresentable_contours()
    {
        var t = new Vector2d(1, 0);
        var n = new Vector2d(0, 1);
        await Assert.That(() => WeldContourGeometry.CreateContourMark(new(1e16, 1e16), t, n, .01, WeldContour.Flush))
            .Throws<ArithmeticException>();
        await Assert.That(() => WeldContourGeometry.CreateContourMark(default, t, n, double.MaxValue, WeldContour.Concave))
            .Throws<ArithmeticException>();

        var nearLimit = new Point2d(0, double.MaxValue - 8e306);
        await Assert.That(WeldContourGeometry.CreateContourMark(nearLimit, t, n, 1e307, WeldContour.Flush) is ProfileLine).IsTrue();
        await Assert.That(() => WeldContourGeometry.CreateContourMark(nearLimit, t, n, 1e307, WeldContour.Convex))
            .Throws<ArithmeticException>();
    }

    /// <summary>Recovers finite Bézier controls for a finite weld arc whose Cartesian tangent control overflows.</summary>
    [Test]
    public async Task Should_lift_an_extreme_weld_arc_without_an_infinite_cartesian_control()
    {
        const double scale = double.MaxValue;
        var arc = (ProfileArc)WeldContourGeometry.CreateContourMark(new(0, scale - 1e307), new(1, 0), new(0, 1),
            1e307, WeldContour.Convex);
        var half = arc.SweepRadians / 2;
        var weight = Math.Cos(half);
        var middleAngle = arc.StartAngleRadians + half;

        await Assert.That(arc.Start.IsFinite && arc.End.IsFinite && arc.Evaluate(.5).IsFinite).IsTrue();
        await Assert.That(double.IsPositiveInfinity(arc.Center.Y + (arc.Radius / weight) * Math.Sin(middleAngle))).IsTrue();
        var span = arc.GetBezierSpans().Single();
        var reversed = arc.Reverse().GetBezierSpans().Single();
        await Assert.That(span.Length).IsEqualTo(3);
        await Assert.That(reversed.Length).IsEqualTo(3);
        await Assert.That(span.Concat(reversed).All(control => double.IsFinite(control.Numerator.MaximumMagnitude))).IsTrue();
        await Assert.That(span[0].Weight).IsEqualTo(1d);
        await Assert.That(span[1].Weight).IsEqualTo(weight);
        await Assert.That(span[2].Weight).IsEqualTo(1d);

        foreach (var parameter in new[] { 0d, .23, .5, .77, 1d })
        {
            // Rational Bézier parameters give unequal angular steps on the same circle.
            var (a, b, c) = Bernstein(parameter);
            var angleOffset = Math.Atan2(Math.Sin(half) * (c - a), weight * (a + c) + b);
            var analytic = arc.Evaluate(.5 + angleOffset / arc.SweepRadians);
            var expected = new Point2d(analytic.X / scale - arc.Center.X / scale, analytic.Y / scale - arc.Center.Y / scale);
            var forward = EvaluateNormalized(span[0], span[1], span[2], parameter);
            var backward = EvaluateNormalized(reversed[0], reversed[1], reversed[2], 1 - parameter);
            await Assert.That(forward.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2e-15);
            await Assert.That(backward.OffsetFrom(expected).Length).IsLessThanOrEqualTo(2e-15);
        }

        Point2d EvaluateNormalized(HomogeneousPoint2d start, HomogeneousPoint2d middle, HomogeneousPoint2d end, double t)
        {
            var (a, b, c) = Bernstein(t);
            var w = a * start.Weight + b * middle.Weight + c * end.Weight;
            return new(
                (a * (start.Numerator.X / scale) + b * (middle.Numerator.X / scale) + c * (end.Numerator.X / scale)) / w - arc.Center.X / scale,
                (a * (start.Numerator.Y / scale) + b * (middle.Numerator.Y / scale) + c * (end.Numerator.Y / scale)) / w - arc.Center.Y / scale);
        }

        static (double A, double B, double C) Bernstein(double t) => ((1 - t) * (1 - t), 2 * (1 - t) * t, t * t);
    }

    /// <summary>Preserves the original stored controls for ordinary circular spans.</summary>
    [Test]
    public async Task Should_keep_the_ordinary_arc_controls_exactly()
    {
        var arc = new ProfileArc(new(7.75, -3.5), 4.25, .12, -.87);
        var half = arc.SweepRadians * .5;
        var weight = Math.Cos(half);
        var (sin, cos) = Math.SinCos(arc.StartAngleRadians + half);
        var apex = arc.Center.Along(new(cos, sin), arc.Radius / weight);
        var span = arc.GetBezierSpans().Single();

        await Assert.That(span[0]).IsEqualTo(new HomogeneousPoint2d(new(arc.Start.X, arc.Start.Y), 1));
        await Assert.That(span[1]).IsEqualTo(new HomogeneousPoint2d(new(apex.X * weight, apex.Y * weight), weight));
        await Assert.That(span[2]).IsEqualTo(new HomogeneousPoint2d(new(arc.End.X, arc.End.Y), 1));
    }

    /// <summary>Refuses an unrepresentable weighted numerator even when both endpoints are finite.</summary>
    [Test]
    public async Task Should_refuse_an_arc_with_a_weighted_control_beyond_the_finite_range()
    {
        var arc = new ProfileArc(new(0, .25 * double.MaxValue), .8 * double.MaxValue, Math.PI / 3, Math.PI / 3);
        await Assert.That(arc.Start.IsFinite && arc.End.IsFinite).IsTrue();
        await Assert.That(Math.Cos(arc.SweepRadians / 2) * .25 + .8).IsGreaterThan(1d);
        await Assert.That(() => arc.GetBezierSpans()).Throws<ArithmeticException>();
    }

    private static async Task AssertNear(Point2d actual, Point2d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThanOrEqualTo(Tolerance);
}
