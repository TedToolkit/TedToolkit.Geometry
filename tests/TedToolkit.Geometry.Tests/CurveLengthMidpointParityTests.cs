// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Native api_queries.rs::curve_length_and_midpoint_is_the_two_queries_in_turn.

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class CurveLengthMidpointParityTests
{
    [Test]
    public async Task Should_measure_the_native_line_circle_polyline_and_cubic_midpoints()
    {
        var line = new LineSegment3d(default, new(40, 3, 1));
        var lineResult = ((ICurve3d)line).GetLengthAndMidpoint(new(0, 1))!.Value;
        await Assert.That(lineResult.Length).IsEqualTo(new Vector3d(40, 3, 1).Length);
        await Assert.That(lineResult.Midpoint).IsEqualTo(new Point3d(20, 1.5, .5));

        var circle = new Circle3d(Frame3d.Identity.Translate(new(1, 2, 3)), 4);
        var range = new ParameterInterval(.3, Math.PI);
        var circleResult = ((ICurve3d)circle).GetLengthAndMidpoint(range)!.Value;
        await Assert.That(circleResult.Length).IsEqualTo(4 * range.Length);
        await Assert.That(circleResult.Midpoint.OffsetFrom(circle.Evaluate(range.Midpoint)).Length).IsLessThan(1e-13);

        var polyline = new Polyline3d([default, new(3, 0, 0), new(3, 4, 0)]);
        var chain = polyline.GetLengthAndMidpoint(new(0, 2))!.Value;
        await Assert.That(chain.Length).IsEqualTo(7);
        await Assert.That(chain.Midpoint.OffsetFrom(new Point3d(3, .5, 0)).Length).IsLessThan(1e-8);
        var clipped = polyline.GetLengthAndMidpoint(new(.5, 1.5))!.Value;
        await Assert.That(clipped.Length).IsEqualTo(3.5);
        await Assert.That(clipped.Midpoint.OffsetFrom(new Point3d(3, .25, 0)).Length).IsLessThan(1e-8);

        var spline = new BSplineCurve(3, [default, new(10, 5, 0), new(20, -3, 2), new(30, 4, 1)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var cubic = spline.GetLengthAndMidpoint(new(0, 1))!.Value;
        var length = spline.GetArcLength(new(0, 1), 1e-9);
        var parameter = spline.FindParameterAtArcLength(0, length * .5, 1e-9).Parameter;
        await Assert.That(BitConverter.DoubleToInt64Bits(cubic.Length)).IsEqualTo(BitConverter.DoubleToInt64Bits(length));
        await Assert.That(cubic.Midpoint).IsEqualTo(spline.Evaluate(parameter));
        await Assert.That(Math.Abs(spline.GetArcLength(new(0, parameter), 1e-9) - length * .5)).IsLessThan(1e-7);
    }

    [Test]
    public async Task Should_preserve_portable_curve_clock_and_refuse_zero_length_and_invalid_limits()
    {
        var record = new PolylineRecord([default, new(3, 0, 0), new(3, 4, 0)]);
        var measured = CurveOperations.GetLengthAndMidpoint(record, new(0, 2))!.Value;
        await Assert.That(measured.Length).IsEqualTo(7);
        await Assert.That(measured.Midpoint.OffsetFrom(new Point3d(3, .5, 0)).Length).IsLessThan(1e-8);
        var line = new LineSegment3d(default, new(10, 0, 0));
        await Assert.That(line.GetLengthAndMidpoint(new(.5, .5))).IsNull();
        await Assert.That(new LineSegment3d(default, default).GetLengthAndMidpoint(new(0, 1))).IsNull();
        await Assert.That(() => line.GetLengthAndMidpoint(new(-1, 1))).Throws<ArgumentOutOfRangeException>();
        var supporting = CurveOperations.GetLengthAndMidpoint(new SegmentRecord(default, new(10, 0, 0)), new(-1, 2))!.Value;
        await Assert.That(supporting.Length).IsEqualTo(30);
        await Assert.That(supporting.Midpoint).IsEqualTo(new Point3d(5, 0, 0));
        var tiny = line.GetLengthAndMidpoint(new(0, 5e-13))!.Value;
        await Assert.That(tiny.Length).IsEqualTo(5e-12);
        await Assert.That(tiny.Midpoint).IsEqualTo(line.Start);
        var wrapped = CurveOperations.GetLengthAndMidpoint(new CircleRecord(default, new(1, 0, 0), new(0, 1, 0), 4), new(-.3, .3))!.Value;
        await Assert.That(wrapped.Length).IsEqualTo(2.4);
        await Assert.That(wrapped.Midpoint.OffsetFrom(new Point3d(4, 0, 0)).Length).IsLessThan(1e-13);
        var cancelled = new CancellationToken(canceled: true);
        await Assert.That(() => line.GetLengthAndMidpoint(new(0, 1), cancelled)).Throws<OperationCanceledException>();
    }
}
