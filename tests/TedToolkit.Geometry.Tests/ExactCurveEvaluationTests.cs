// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using System.Collections.Immutable;
using System.Text.Json;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class ExactCurveEvaluationTests
{
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);
    private static readonly ImmutableArray<double> Linear = [0, 0, 1, 1];
    private static readonly ImmutableArray<double> Quadratic = [0, 0, 0, 1, 1, 1];

    [Test]
    public async Task Should_match_line_and_conic_parameters_across_oriented_intervals()
    {
        var line = new SegmentRecord(new(1, 2, 3), new(3, 5, 4));
        var point = new SegmentRecord(X, X);
        var overflow = new SegmentRecord(new(double.MaxValue, 0, 0), new(-double.MaxValue, 0, 0));
        var circle = new CircleRecord(new(1, 2, 3), Y, Z, 2);
        var ellipse = new EllipseRecord(new(1, 2, 3), Y, Z, 4, 2);
        foreach (var (key, record, start, end, fraction) in new (string, CurveRecord, double, double, double)[]
        {
            ("line-extrapolate", line, -1, 3, .75),
            ("line-reversed", line, 3, -1, .25),
            ("line-stationary", point, 0, 1, .5),
            ("line-overflow", overflow, 0, 1, 0),
            ("line-zero-range", line, 1, 1, .5),
            ("line-infinite-range", line, 0, double.PositiveInfinity, .5),
            ("line-negative-fraction", line, 0, 1, -.1),
            ("line-fraction-nan", line, 0, 1, double.NaN),
            ("circle-beyond-turn", circle, Math.Tau, 2 * Math.Tau, .25),
            ("circle-reversed", circle, Math.PI, -Math.PI, .25),
            ("ellipse-negative", ellipse, -Math.PI, 0, .5),
        })
            await CompareFraction(key, record, start, end, fraction);
        await CompareGeometry("geometry-line", line, 1.25);
        await CompareGeometry("geometry-stationary", point, .5);
        await CompareGeometry("geometry-circle", circle, Math.PI * .25);
        await CompareGeometry("geometry-ellipse", ellipse, Math.PI * .25);

        var evaluator = new ExactCurve3d(JsonSerializer.Deserialize<CurveRecord>(JsonSerializer.Serialize<CurveRecord>(circle))!);
        await Assert.That(evaluator.TryEvaluateAtParameter(0, out var atStart)).IsTrue();
        await Assert.That(atStart.Point).IsEqualTo(new Point3d(1, 4, 3));
        await Assert.That(atStart.Derivative).IsEqualTo(new Vector3d(0, 0, 2));
    }

    [Test]
    public async Task Should_match_polyline_corner_rules_and_spline_end_span_continuation()
    {
        var corners = new PolylineRecord([default, new(2, 0, 0), new(2, 3, 0)]);
        var zero = new PolylineRecord([default, default, X]);
        var polynomial = new SplineCurveRecord(2, [default, new(1, 2, 0), new(3, 1, 0)], Quadratic, []);
        var linear = new SplineCurveRecord(1, [default, new(2, 1, 0)], Linear, []);
        var sloped = new SplineCurveRecord(1, [default, X, new(1, 1, 0)], [0, 0, .5, 1, 1], []);
        var open = new SplineCurveRecord(2, [default, new(1, 2, 0), new(3, 1, 0), new(5, 4, 0)], [0, 1, 2, 3, 4, 5, 6], []);
        var high = new SplineCurveRecord(17, [.. new Coordinate3[18]], [.. new double[18], .. Enumerable.Repeat(1d, 18)], []);
        var rational = new HomogeneousSplineCurveRecord(2, [new(default, 1), new(new(.5, 1, 0), .5), new(new(3, 1, 0), 1)], Quadratic);
        var rationalLine = new HomogeneousSplineCurveRecord(1, [new(default, 1), new(X, 2)], Linear);
        var weightedLine = new SplineCurveRecord(1, [default, new(.5, 0, 0)], Linear, [1, 2]);
        var pole = new HomogeneousSplineCurveRecord(1, [new(default, 1), new(X, -1)], Linear);
        foreach (var (key, record, start, end, fraction) in new (string, CurveRecord, double, double, double)[]
        {
            ("polyline-joint", corners, 0, 2, .5),
            ("polyline-terminal", corners, 0, 2, 1),
            ("polyline-before", corners, -2, -1, .75),
            ("polyline-after", corners, 3, 4, .75),
            ("polyline-reversed-at-joint", corners, 2, 0, .5),
            ("polyline-stationary", zero, 0, 1, .5),
            ("spline-internal", polynomial, 0, 1, .4),
            ("spline-reversed", polynomial, .9, .1, .6),
            ("spline-continued", polynomial, 1, 2, .5),
            ("spline-two-controls", linear, 0, 1, .25),
            ("spline-three-controls", sloped, 0, 1, .5),
            ("spline-open", open, 0, 6, .125),
            ("spline-degree-limit", high, 0, 1, .4),
            ("rational-internal", rational, 0, 1, .4),
            ("rational-continued", rational, 1, 2, .5),
            ("rational-two-controls", rationalLine, 0, 1, .25),
            ("rational-negative-continuation", weightedLine, -3, -1.5, .5),
            ("rational-pole", pole, 0, 1, .5),
        })
            await CompareFraction(key, record, start, end, fraction);
        await CompareGeometry("geometry-polyline", corners, 1);
        await CompareGeometry("geometry-spline", polynomial, .4);
        await CompareGeometry("geometry-spline-continued", polynomial, 1.5);
        await CompareGeometry("geometry-spline-rounded-end", polynomial, 1 + 5e-10);
        await CompareGeometry("geometry-rational", rational, .4);
        await CompareGeometry("geometry-rational-continued", rational, 1.5);
        await CompareGeometry("geometry-rational-negative-continuation", weightedLine, -2);
        await CompareGeometry("geometry-pole", pole, .5);
    }

    [Test]
    public async Task Should_match_intersection_leader_derivatives_and_intrinsic_curvature()
    {
        var xy = new PlaneSurfaceRecord(default, X, Y);
        var xz = new PlaneSurfaceRecord(default, X, Z);
        var guide = new SplineCurveRecord(2, [new(0, .1, .15), new(1, 1, -.1), new(3, .2, .4)], Quadratic, []);
        var planes = new SurfaceIntersectionCurveRecord(xy, xz, guide, 1e-7);
        var tangent = new SurfaceIntersectionCurveRecord(xy, xy, guide, 1e-7);
        var unsupported = new SurfaceIntersectionCurveRecord(xy, xz, new SegmentRecord(default, X), 1e-7);
        var sphere = new SphereSurfaceRecord(new(default, X, Y), 2);
        var circularGuide = new PolylineRecord([new(2.1, -.5, .1), new(2.1, .5, .1)]);
        var circular = new SurfaceIntersectionCurveRecord(sphere, xy, circularGuide, 1e-7);
        foreach (var (key, record, start, end, fraction) in new (string, CurveRecord, double, double, double)[]
        {
            ("trace-planes", planes, 0, 1, .43),
            ("trace-reversed", planes, .8, .2, .35),
            ("trace-continued", planes, 1, 1.2, .4),
            ("trace-tangent", tangent, 0, 1, .4),
            ("trace-invalid-leader", unsupported, 0, 1, .4),
            ("trace-circle", circular, 0, 1, .67),
        })
            await CompareFraction(key, record, start, end, fraction);
        await CompareGeometry("geometry-trace-planes", planes, .43);
        await CompareGeometry("geometry-trace-circle", circular, .67);
        await CompareGeometry("geometry-trace-tangent", tangent, .43);

        var evaluator = new ExactCurve3d(planes);
        const double station = .43;
        const double step = 1e-5;
        await Assert.That(evaluator.TryEvaluateAtParameter(station, out var middle)).IsTrue();
        await Assert.That(evaluator.TryEvaluateAtParameter(station + step, out var after)).IsTrue();
        await Assert.That(evaluator.TryEvaluateAtParameter(station - step, out var before)).IsTrue();
        var estimate = after.Point.OffsetFrom(before.Point).Divide(2 * step);
        await Assert.That(estimate.Subtract(middle.Derivative).Length).IsLessThan(1e-8);
    }

    /// <summary>Uses the native raw surface-normal cutoff for guided Record evaluation.</summary>
    [Test]
    [Arguments(5e-10, false)]
    [Arguments(1e-9, false)]
    [Arguments(1.0000000000000003e-9, true)]
    [Arguments(1e160, false)]
    public async Task Should_resolve_the_record_intersection_when_the_raw_normal_can_be_normalized(double scale, bool expected)
    {
        var first = new PlaneSurfaceRecord(default, X, new(0, scale, 0));
        var second = new PlaneSurfaceRecord(default, X, Z);
        var guide = new PolylineRecord([new(0, .25, .125), new(2, .25, .125)]);
        var evaluator = new ExactCurve3d(new SurfaceIntersectionCurveRecord(first, second, guide, 1e-7));

        await Assert.That(evaluator.TryEvaluateAtParameter(.5, out var sample)).IsEqualTo(expected);
        await Assert.That(evaluator.TryGetDifferentialGeometry(.5, out var geometry)).IsEqualTo(expected);
        if (expected)
        {
            await Assert.That(sample.Point).IsEqualTo(new Point3d(1, 0, 0));
            await Assert.That(sample.Derivative).IsEqualTo(new Vector3d(2, 0, 0));
            await Assert.That(geometry.CurvatureVector).IsEqualTo(default(Vector3d));
        }

        var kernel = new SurfaceIntersectionCurve3d(
            new PlanarSurface3d(default, new(1, 0, 0), new(0, scale, 0)),
            new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1)),
            new LineSegment3d(new(0, .25, .125), new(2, .25, .125)), 1e-7);
        await Assert.That(kernel.TryEvaluate(.5, out var point)).IsTrue();
        await Assert.That(point.Point).IsEqualTo(new Point3d(1, 0, 0));
    }

    private static async Task CompareFraction(string key, CurveRecord record, double start, double end, double fraction)
    {
        ExactCurve3d evaluator;
        try
        {
            evaluator = new(record);
        }
        catch (ArgumentException)
        {
            await Compare(key, [-1]);
            return;
        }
        var linear = evaluator.IsLinear ? 1d : 0d;
        if (evaluator.TryEvaluateAtFraction(start, end, fraction, out var sample))
            await Compare(key, [1, linear, .. Read(sample.Point), .. Read(sample.Derivative)]);
        else
            await Compare(key, [0, linear]);
    }

    private static async Task CompareGeometry(string key, CurveRecord record, double parameter)
    {
        var evaluator = new ExactCurve3d(record);
        await Compare(key, evaluator.TryGetDifferentialGeometry(parameter, out var geometry)
            ? [1, .. Read(geometry.Point), .. Read(geometry.UnitTangent), .. Read(geometry.CurvatureVector)]
            : [0]);
    }

    private static double[] Read(Point3d point) => [point.X, point.Y, point.Z];

    private static double[] Read(Vector3d vector) => [vector.X, vector.Y, vector.Z];

    private static async Task Compare(string key, double[] actual)
    {
        var reference = await SolidCoreReference.ReadObservations("exact_curves", "TEDTOOLKIT_EXACT_CURVES_REFERENCE");
        var expected = reference[key];
        await Assert.That(actual.Length).IsEqualTo(expected.Length).Because(key);
        for (var i = 0; i < expected.Length; i++)
            await Assert.That(actual[i]).IsEqualTo(expected[i]).Within(1e-9).Because($"{key}, value {i}");
    }
}
