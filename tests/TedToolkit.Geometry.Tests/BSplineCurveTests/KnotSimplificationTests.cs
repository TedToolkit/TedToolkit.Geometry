// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts TestSmRemoveCurveKnots and the fitting and editing blocks of my_test_bsplinecurve_nlib, USD BRep v1.0.2.

namespace TedToolkit.Geometry.Tests.BSplineCurveTests;

internal sealed class KnotSimplificationTests
{
    [Test]
    public async Task Should_remove_the_original_redundant_linear_knot()
    {
        var source = new BSplineCurve(1, [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0)], [0, 0, .5, 1, 1]);
        var (simplified, removed) = source.RemoveKnots();

        await Assert.That(removed).IsEqualTo(1);
        await Assert.That(simplified.Knots.Length).IsEqualTo(4);
        await Assert.That(simplified.Evaluate(.5)).IsEqualTo(new Point3d(1, 0, 0));
        var (homogeneous, homogeneousCount) = source.ToHomogeneousCurve().RemoveKnots();
        await Assert.That(homogeneousCount).IsEqualTo(removed);
        await Assert.That(homogeneous.Knots.Length).IsEqualTo(simplified.Knots.Length);
        await Assert.That(homogeneous.Evaluate(.5)).IsEqualTo(simplified.Evaluate(.5));
    }

    [Test]
    public async Task Should_fit_and_edit_the_original_nlib_curves()
    {
        Point3d[] data =
        [
            new(-1, .5, .6), new(0, .5, .5), new(1, 1, .4), new(0, 1.5, .3), new(-1, 2, .2),
            new(1, 4.5, .1), new(0, 3.5, 0), new(-1, 4, -.1), new(1, 5, -.2), new(-1, 6, -.3),
            new(0, 6.5, -.4), new(1, 7, -.5), new(0, 7.5, -.6), new(-1, 8, -.5),
            new(0, 8.5, -.4), new(1, 9, -.3), new(-1, 9.5, -.2),
        ];
        const double tolerance = 1e-5;
        var fitted = BSplineCurve.TryApproximatePoints(data, out var approximation, tolerance: tolerance);
        await Assert.That(fitted).IsTrue();
        await Assert.That(approximation!.Degree).IsEqualTo(3);
        var maximumError = data.Max(point => approximation.SolvePoint(point, new(SingleResult: true)).Single().Distance);
        await Assert.That(maximumError).IsLessThanOrEqualTo(tolerance);

        var interpolated = BSplineCurve.TryInterpolateCubicC1(data, out var cubic);
        await Assert.That(interpolated).IsTrue();
        await Assert.That(cubic!.Degree).IsEqualTo(3);
        await Assert.That(cubic.ControlPoints.Length).IsEqualTo(2 * data.Length);
        for (var i = 0; i < data.Length; i++)
        {
            var parameter = cubic.Knots[2 * i + 2];
            var (position, left) = cubic.EvaluateWithDerivative(parameter, SplineKnotSide.Left);
            var (_, right) = cubic.EvaluateWithDerivative(parameter, SplineKnotSide.Right);
            var pointError = double.Hypot(double.Hypot(position.X - data[i].X, position.Y - data[i].Y), position.Z - data[i].Z);
            var tangentError = double.Hypot(double.Hypot(left.X - right.X, left.Y - right.Y), left.Z - right.Z);
            await Assert.That(pointError).IsLessThanOrEqualTo(1e-12);
            await Assert.That(tangentError).IsLessThanOrEqualTo(1e-10);
            if (i > 0 && i < data.Length - 1)
                await Assert.That(cubic.Knots[2 * i + 3]).IsEqualTo(parameter);
        }

        var arcInterpolated = BSplineCurve.TryInterpolateCircularArcs(data, out var arcs);
        await Assert.That(arcInterpolated).IsTrue();
        await Assert.That(arcs!.Degree).IsEqualTo(2);
        await Assert.That(arcs.Weights.Length).IsEqualTo(arcs.ControlPoints.Length);
        var arcEnds = arcs.Knots.ToArray().Distinct().ToArray();
        var previousSampleParameter = -1.0;
        foreach (var point in data)
        {
            var nextSampleParameter = arcs.SolvePoint(point)
                .Where(solution => solution.Distance <= 1e-12 && solution.Parameters.Min > previousSampleParameter)
                .Select(solution => solution.Parameters.Min).DefaultIfEmpty(-1).Min();
            await Assert.That(nextSampleParameter).IsGreaterThan(previousSampleParameter);
            previousSampleParameter = nextSampleParameter;
        }
        foreach (var parameter in arcEnds.Skip(1).SkipLast(1))
        {
            var (leftPosition, leftDerivative) = arcs.EvaluateWithDerivative(parameter, SplineKnotSide.Left);
            var (rightPosition, rightDerivative) = arcs.EvaluateWithDerivative(parameter, SplineKnotSide.Right);
            await Assert.That(Length(Difference(leftPosition, rightPosition))).IsLessThanOrEqualTo(1e-12);
            var a = Unit(leftDerivative);
            var b = Unit(rightDerivative);
            await Assert.That(Length(new(a.X - b.X, a.Y - b.Y, a.Z - b.Z))).IsLessThanOrEqualTo(1e-10);
        }

        var inserted = Create(5, -2.5);
        await Assert.That(inserted.InsertKnot(.3456789, 2).Knots.Length).IsEqualTo(inserted.Knots.Length + 2);
        await Assert.That(inserted.ToHomogeneousCurve().InsertKnot(.3456789, 2).Knots.Length).IsEqualTo(inserted.Knots.Length + 2);
        var refined = Create(-5, 2.5);
        double[] newKnots = [.25, .35, .45, .55, .65, .75];
        await Assert.That(refined.InsertKnots(newKnots).Knots.Length).IsEqualTo(refined.Knots.Length + 6);
        await Assert.That(refined.ToHomogeneousCurve().InsertKnots(newKnots).Knots.Length).IsEqualTo(refined.Knots.Length + 6);

        var spline = Create(10, -5);
        var originStart = spline.ControlPoints[0];
        var originEnd = spline.ControlPoints[^1];
        var line = new LineSegment3d(originStart, originEnd);
        var arc = new CircularArc3d(new Circle3d(Frame3d.FromEulerAngles(0, 0, 0, originStart), 2), Math.PI / 2, Math.PI);
        Point3d arcStart = new(9, -2.5, .6), arcEnd = new(7, -4.5, .6);
        Vector3d lineTangent = Difference(originEnd, originStart), arcStartTangent = new(-1, 0, 0), arcEndTangent = new(0, -1, 0);
        var splineStartTangent = Difference(data[1], data[0]);
        var splineEndTangent = Difference(data[^1], data[^2]);
        var movedStart = Offset(originStart);
        var movedEnd = Offset(originEnd);

        for (var i = 0; i < 5; i++)
        {
            var newStart = Position(i, originStart, movedStart, atStart: true);
            var newEnd = Position(i, originEnd, movedEnd, atStart: false);
            var splineStart = new CurveEndpointTarget(newStart,
                i == 1 ? Add(splineStartTangent, new(.4, .4, .4)) : i == 4 ? splineStartTangent : null);
            var splineEnd = new CurveEndpointTarget(newEnd,
                i == 3 ? Add(splineEndTangent, new(.4, .4, .4)) : i == 4 ? splineEndTangent : null);
            spline = (BSplineCurve)await CheckDeformation(spline, splineStart, splineEnd, staysLine: false);

            var lineStart = new CurveEndpointTarget(newStart,
                i == 1 ? Add(lineTangent, new(0, .1, .1)) : i == 4 ? lineTangent : null, AllowTangentToChange: true);
            var lineEnd = new CurveEndpointTarget(newEnd,
                i == 3 ? Add(lineTangent, new(.1, 0, .1)) : i == 4 ? lineTangent : null, AllowTangentToChange: true);
            var changedLine = await CheckDeformation(line, lineStart, lineEnd, i is 0 or 2);
            if (changedLine is LineSegment3d segment)
                line = segment;

            var startArc = new CurveEndpointTarget(Position(i, arcStart, Offset(arcStart), atStart: true),
                i == 1 ? Add(arcStartTangent, new(0, .1, .1)) : i == 4 ? arcStartTangent : null, AllowTangentToChange: true);
            var endArc = new CurveEndpointTarget(Position(i, arcEnd, Offset(arcEnd), atStart: false),
                i == 3 ? Add(arcEndTangent, new(.1, 0, .1)) : i == 4 ? arcEndTangent : null, AllowTangentToChange: true);
            await CheckDeformation(arc, startArc, endArc, staysLine: false);
        }

        var source = Create(-8, 4);
        var (simplified, _) = source.RemoveKnots(tolerance, derivativeOrder: 1);
        var homogeneousSource = source.ToHomogeneousCurve();
        var (homogeneous, _) = homogeneousSource.RemoveKnots(tolerance, derivativeOrder: 1);
        await Assert.That(simplified.EvaluateWithDerivative(0)).IsEqualTo(source.EvaluateWithDerivative(0));
        await Assert.That(simplified.EvaluateWithDerivative(1)).IsEqualTo(source.EvaluateWithDerivative(1));
        await Assert.That(homogeneous.EvaluateWithDerivative(0)).IsEqualTo(homogeneousSource.EvaluateWithDerivative(0));
        await Assert.That(homogeneous.EvaluateWithDerivative(1)).IsEqualTo(homogeneousSource.EvaluateWithDerivative(1));
        for (var i = 0; i <= 32; i++)
        {
            var before = source.Evaluate(i / 32.0);
            var after = simplified.Evaluate(i / 32.0);
            var deviation = double.Hypot(double.Hypot(before.X - after.X, before.Y - after.Y), before.Z - after.Z);
            await Assert.That(deviation).IsLessThanOrEqualTo(tolerance);
            var projected = homogeneous.Evaluate(i / 32.0);
            var homogeneousDeviation = double.Hypot(double.Hypot(before.X - projected.X, before.Y - projected.Y), before.Z - projected.Z);
            await Assert.That(homogeneousDeviation).IsLessThanOrEqualTo(tolerance);
        }

        var single = Create(10, -5);
        await Assert.That(single.RemoveKnot(.01, tolerance).RemovedCount).IsEqualTo(0);

        BSplineCurve Create(double x, double y) =>
            BSplineCurve.CreateCubicFromControlPoints(data.Select(point => new Point3d(point.X + x, point.Y + y, point.Z)).ToArray());
    }

    private static async Task<ICurve3d> CheckDeformation(ICurve3d source, CurveEndpointTarget start, CurveEndpointTarget end, bool staysLine)
    {
        var result = source.DeformEndpoints(start, end);
        await Assert.That(result is LineSegment3d).IsEqualTo(staysLine);
        await Assert.That(result is BSplineCurve).IsEqualTo(!staysLine);
        await CheckEnd(source.DomainStart, result.DomainStart, SplineKnotSide.Right, start);
        await CheckEnd(source.DomainEnd, result.DomainEnd, SplineKnotSide.Left, end);
        return result;

        async Task CheckEnd(double from, double to, SplineKnotSide side, CurveEndpointTarget target)
        {
            var before = source.EvaluateJet(from, side);
            var after = result.EvaluateJet(to, side);
            await Assert.That(Length(Difference(after.Position, target.Position ?? before.Position))).IsLessThanOrEqualTo(1e-12);
            if (!staysLine)
            {
                var tangent = target.TangentDirection ?? before.FirstDerivative;
                var expected = Unit(tangent);
                var actual = Unit(after.FirstDerivative);
                await Assert.That(Length(new(actual.X - expected.X, actual.Y - expected.Y, actual.Z - expected.Z)))
                    .IsLessThanOrEqualTo(1e-11);
            }
        }
    }

    private static Point3d? Position(int step, Point3d original, Point3d shifted, bool atStart) =>
        step == 4 ? original : (step < 2) == atStart ? shifted : null;

    private static Point3d Offset(Point3d point) => new(point.X + .1, point.Y + .5, point.Z + .1);

    private static Vector3d Difference(Point3d a, Point3d b) => new(a.X - b.X, a.Y - b.Y, a.Z - b.Z);

    private static Vector3d Add(Vector3d a, Vector3d b) => new(a.X + b.X, a.Y + b.Y, a.Z + b.Z);

    private static double Length(Vector3d value) => double.Hypot(double.Hypot(value.X, value.Y), value.Z);

    private static Vector3d Unit(Vector3d value)
    {
        var length = Length(value);
        return new(value.X / length, value.Y / length, value.Z / length);
    }
}
