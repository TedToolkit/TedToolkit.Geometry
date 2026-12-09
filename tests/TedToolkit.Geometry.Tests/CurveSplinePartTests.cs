// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Covers the bounded representations of curve/curve/bspline_part.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class CurveSplinePartTests
{
    [Test]
    public async Task Should_return_the_existing_spline_and_exclude_other_curve_representations()
    {
        ICurve3d source = new BSplineCurve(1, [new(1, 2, 3), new(3, 4, 5)], [4, 4, 9, 9]);
        var polyline = new Polyline3d([new(1, 2, 3), new(5, 6, 7), new(4, 3, 2)]);
        var unbounded = new Line3d(new(1, 2, 3), new(0, 2, 0));

        await Assert.That(ReferenceEquals(source, source.GetSplinePart())).IsTrue();
        await Assert.That(polyline.GetSplinePart()).IsNull();
        await Assert.That(unbounded.GetSplinePart()).IsNull();
    }

    [Test]
    public async Task Should_keep_the_line_parameter_on_an_explicit_finite_domain()
    {
        var line = new Line3d(new(1, 2, 3), new(2, -3, 1));
        var interval = new ParameterInterval(-2, 4);
        var spline = line.GetSplinePart(interval);

        await Assert.That((spline.DomainStart, spline.DomainEnd, spline.Degree)).IsEqualTo((-2d, 4d, 1));
        foreach (var parameter in new[] { -2d, 0d, 1d, 4d })
            await Assert.That(spline.Evaluate(parameter).OffsetFrom(line.Evaluate(parameter)).Length).IsLessThan(1e-12);
    }

    [Test]
    [Arguments(-1234567d, 1234567d)]
    [Arguments(-1234567d, 4d)]
    [Arguments(-2d, 1234567d)]
    [Arguments(-1111.111d, 1111.111d)]
    [Arguments(-1111.111d, 4d)]
    [Arguments(-2d, 1111.111d)]
    public async Task Should_reject_unbounded_line_interval_encodings(double min, double max)
    {
        var line = new Line3d(new(1, 2, 3), new(2, -3, 1));
        var interval = new ParameterInterval(min, max);

        var error = await Assert.That(() => line.GetSplinePart(interval)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(error!.ParamName).IsEqualTo(nameof(interval));
    }

    [Test]
    [Arguments(1234567d)]
    [Arguments(1111.111d)]
    public async Task Should_keep_finite_line_interval_endpoints_next_to_unbounded_encodings(double bound)
    {
        var line = new Line3d(new(1, 2, 3), new(2, -3, 1));
        ParameterInterval[] intervals =
        [
            new(Math.BitDecrement(-bound), Math.BitIncrement(bound)),
            new(Math.BitIncrement(-bound), Math.BitDecrement(bound)),
        ];

        foreach (var interval in intervals)
        {
            var spline = line.GetSplinePart(interval);
            await Assert.That((spline.DomainStart, spline.DomainEnd)).IsEqualTo((interval.Min, interval.Max));
        }
    }

    [Test]
    public async Task Should_convert_the_bounded_analytic_kinds_without_changing_their_ordered_endpoints()
    {
        var origin = new Point3d(4, -3, 2);
        var frame = Frame3d.Identity.Translate(origin.OffsetFrom(default));
        var circle = new Circle3d(frame, 3);
        var ellipse = new Ellipse3d(frame, 4, 2);
        var hasArc = CircularArc3d.TryCreateThroughPoints(
            circle.Evaluate(-0.2), circle.Evaluate(-1.1), circle.Evaluate(-2), out var circularArc);
        await Assert.That(hasArc).IsTrue();

        ICurve3d[] curves =
        [
            new LineSegment3d(origin, new(7, 3, 1)),
            circle,
            circularArc,
            ellipse,
            new EllipticalArc3d(ellipse, 0.4, -2),
            new Hyperbola3d(frame, 2, 3, new ParameterInterval(-0.7, 1.1)),
            new Parabola3d(frame, 2, new ParameterInterval(-0.6, 0.7)),
        ];

        foreach (var curve in curves)
        {
            var spline = curve.GetSplinePart();
            await Assert.That(spline).IsNotNull();
            await Assert.That(spline!.Evaluate(spline.DomainStart).OffsetFrom(curve.Evaluate(curve.DomainStart)).Length).IsLessThan(1e-10);
            await Assert.That(spline.Evaluate(spline.DomainEnd).OffsetFrom(curve.Evaluate(curve.DomainEnd)).Length).IsLessThan(1e-10);
        }
    }
}
