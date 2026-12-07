using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableCurveOffsetTests
{
    private static readonly Coordinate3 Center = new(4, -3, 2);

    [Test]
    [Arguments(false, "horizontal", .8)]
    [Arguments(true, "vertical", -.7)]
    public async Task Should_offset_segments_exactly_in_the_default_and_fallback_planes(
        bool vertical, string key, double distance)
    {
        var start = vertical ? new Coordinate3(4, 1, -2) : default;
        var end = vertical ? new Coordinate3(4, 1, 3) : new(6, 0, 0);
        var source = new SegmentRecord(start, end);
        var (record, deviation) = CurveOperations.OffsetCurve(source, distance);
        await Assert.That(record is SegmentRecord).IsTrue();
        await Assert.That(deviation).IsEqualTo(0);
        var offset = CurveConverter.ToKernel(record);
        var expected = (await LoftCircleMatchingTests.ReadNative())[$"portable-offset-{key}"];
        await Assert.That(expected[0]).IsEqualTo(1);
        double[] fractions = [0, .2, .5, .8, 1];
        for (var i = 0; i < fractions.Length; i++)
            await Assert.That(offset.Evaluate(fractions[i]).OffsetFrom(ReadPoint(expected, 1 + 3 * i)).Length)
                .IsLessThan(2e-13);
        await Assert.That(((LineSegment3d)CurveConverter.ToKernel(source)).Start).IsEqualTo(new(start.X, start.Y, start.Z));
    }

    [Test]
    public async Task Should_preserve_a_circle_or_collapse_it_under_the_native_radius_rule()
    {
        var source = new CircleRecord(Center, new(1, 0, 0), new(0, 1, 0), 3);
        var reference = await LoftCircleMatchingTests.ReadNative();
        var (enlarged, deviation) = CurveOperations.OffsetCurve(source, .4);
        var circle = (Circle3d)CurveConverter.ToKernel(enlarged);
        await Assert.That(circle.Radius).IsEqualTo(3.4).Within(2e-14);
        await Assert.That(deviation).IsEqualTo(0);
        var native = reference["portable-offset-circle"];
        await Assert.That(native[0]).IsEqualTo(2);
        for (var i = 1; i < native.Length; i += 3)
        {
            var radial = ReadPoint(native, i).OffsetFrom(circle.Center);
            await Assert.That(radial.Length).IsEqualTo(circle.Radius).Within(3e-12);
            await Assert.That(radial.Dot(circle.Frame.ZAxis)).IsEqualTo(0).Within(2e-14);
        }
        await Assert.That(circle.Evaluate(0).OffsetFrom(ReadPoint(native, 1)).Length).IsLessThan(3e-12);

        var (collapsed, collapseDeviation) = CurveOperations.OffsetCurve(source, -3.0005);
        var constant = (BSplineCurve)CurveConverter.ToKernel(collapsed);
        var nativeCollapse = reference["portable-offset-collapse"];
        await Assert.That(nativeCollapse[0]).IsEqualTo(3);
        await Assert.That(constant.Degree).IsEqualTo(1);
        await Assert.That(collapseDeviation).IsEqualTo(0);
        for (var i = 0; i <= 4; i++)
            await Assert.That(constant.Evaluate(i * .25).OffsetFrom(ReadPoint(nativeCollapse, 1 + 3 * i)).Length)
                .IsLessThan(2e-13);
        await Assert.That(source.Radius).IsEqualTo(3);
    }

    [Test]
    [Arguments(false, "spline", -.25)]
    [Arguments(true, "ellipse", .35)]
    public async Task Should_fit_the_native_offset_trace_in_both_directions(bool ellipse, string key, double distance)
    {
        CurveRecord source = ellipse
            ? new EllipseRecord(Center, new(1, 0, 0), new(0, 1, 0), 3, 1.5)
            : new SplineCurveRecord(3, [default, new(1, 2, 0), new(3, 2.8, 0), new(4, 1, 0)],
                [0, 0, 0, 0, 1, 1, 1, 1], []);
        var (record, deviation) = CurveOperations.OffsetCurve(source, distance);
        var managed = (BSplineCurve)CurveConverter.ToKernel(record);
        var values = (await LoftCircleMatchingTests.ReadNative())[$"portable-offset-{key}"];
        var native = ReadSpline(values);
        var closest = new CurvePointSearchOptions(SingleResult: true);
        await Assert.That(deviation).IsLessThanOrEqualTo(.001);
        for (var i = 0; i <= 24; i++)
        {
            var fraction = i / 24d;
            var a = managed.Evaluate(double.Lerp(managed.DomainStart, managed.DomainEnd, fraction));
            var b = native.Evaluate(double.Lerp(native.DomainStart, native.DomainEnd, fraction));
            await Assert.That(managed.SolvePoint(b, closest).Single().Distance).IsLessThan(.002);
            await Assert.That(native.SolvePoint(a, closest).Single().Distance).IsLessThan(.002);
        }
    }

    [Test]
    public async Task Should_refuse_a_negative_radius_and_a_discontinuous_tangent()
    {
        var expected = (await LoftCircleMatchingTests.ReadNative())["portable-offset-refusals"];
        await Assert.That(expected.SequenceEqual(new double[] { 1, 1 })).IsTrue();
        var circle = new CircleRecord(Center, new(1, 0, 0), new(0, 1, 0), 3);
        await Assert.That(() => CurveOperations.OffsetCurve(circle, -3.01)).Throws<InvalidOperationException>();
        var corner = new SplineCurveRecord(1, [default, new(1, 0, 0), new(1, 1, 0)], [0, 0, .5, 1, 1], []);
        await Assert.That(() => CurveOperations.OffsetCurve(corner, .25)).Throws<InvalidOperationException>();
    }

    private static Point3d ReadPoint(double[] values, int start) => AdvancedSplineGeometryParityTests.ReadPoint(values, start);

    private static BSplineCurve ReadSpline(double[] values)
    {
        var degree = (int)values[0];
        var count = (int)values[1];
        var controls = new Point3d[count];
        var weights = values[2] == 0 ? [] : new double[count];
        var start = 5 + degree + count;
        for (var i = 0; i < count; i++)
        {
            controls[i] = ReadPoint(values, start + 4 * i);
            if (weights.Length > 0)
                weights[i] = values[start + 4 * i + 3];
        }
        return new(degree, controls, values.AsSpan(4, start - 4), weights);
    }
}
