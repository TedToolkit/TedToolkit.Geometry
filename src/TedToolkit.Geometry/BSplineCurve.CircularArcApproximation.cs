// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts approx_circ_arc_with_crv_data in SolidCore's nurbs/crv_approx.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal static BSplineCurve ApproximateCircularArc(CircularArc3d arc, int controlPointCount, int degree,
        Point3d? startPoint, Point3d? endPoint)
    {
        if (degree is < 2 or > 4)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (controlPointCount <= degree)
            throw new ArgumentOutOfRangeException(nameof(controlPointCount));
        var requestedIntervals = (degree == 2 ? 4.4 : 4) * (controlPointCount - 1);
        if (requestedIntervals >= MaximumGlobalPolynomialFitIntervals + 1)
            throw new ArgumentOutOfRangeException(nameof(controlPointCount), "The fit requires too many samples.");
        var sweep = arc.EndAngleRadians - arc.StartAngleRadians;
        if (!(arc.Circle.Radius > 0 && sweep > 0))
            throw new ArgumentException("The arc must have a positive radius and sweep.", nameof(arc));
        if (startPoint is { IsFinite: false } || endPoint is { IsFinite: false })
            throw new ArgumentException("Explicit endpoints must be finite.");

        var startJet = arc.Circle.EvaluateAngularJet(arc.StartAngleRadians);
        var endJet = arc.Circle.EvaluateAngularJet(arc.EndAngleRadians);
        var start = startPoint ?? startJet.Position;
        var end = endPoint ?? endJet.Position;
        var closed = sweep > 359.9999 * (Math.PI / 180);
        if (closed)
            sweep = Math.Tau;
        var first = startJet.FirstDerivative.Scale(sweep);
        var last = closed ? first : endJet.FirstDerivative.Scale(sweep);
        if (!first.IsFinite || !last.IsFinite)
            throw new ArithmeticException("The endpoint derivatives exceed the finite range.");

        if (controlPointCount == degree + 1)
        {
            if (degree == 2)
            {
                var middle = IntersectArcTangents(start, end, first, last);
                return new(2, [start, middle, end], [0, 0, 0, 1, 1, 1]);
            }
            var midpoint = arc.Circle.EvaluateAngularJet(arc.StartAngleRadians + .5 * sweep).Position;
            return Interpolate(degree == 3 ? [start, end] : [start, midpoint, end], degree,
                SplineInterpolationParameterization.Uniform, [first], [last]);
        }

        var sampleIntervals = (int)requestedIntervals;
        var sites = new double[sampleIntervals + 1];
        var samples = new Point3d[sites.Length];
        sites[^1] = 1;
        samples[0] = start;
        samples[^1] = end;
        var step = 1.0 / sampleIntervals;
        for (var i = 1; i < sampleIntervals; i++)
        {
            sites[i] = i * step;
            samples[i] = arc.Circle.EvaluateAngularJet(arc.StartAngleRadians + sites[i] * sweep).Position;
        }
        if (degree != 2)
        {
            var knots = SplineKnots.CreateUniformClamped(controlPointCount, degree);
            return SolveApproximation(samples, sites, degree, knots, [first], [last]) ??
                throw new ArithmeticException("The endpoint-constrained circular fit could not be solved.");
        }

        var quadraticKnots = ApproximationKnots(sites, controlPointCount, 2);
        var quadratic = SolveApproximation(samples, sites, 2, quadraticKnots, [], []) ??
            throw new ArithmeticException("The quadratic circular fit could not be solved.");
        var controls = quadratic.ControlPoints.ToArray();
        controls[1] = ProjectArcTangentControl(controls[1], start, first);
        controls[^2] = ProjectArcTangentControl(controls[^2], end, last);
        return new(2, controls, quadraticKnots);
    }

    private static Point3d IntersectArcTangents(Point3d start, Point3d end, Vector3d first, Vector3d last)
    {
        if (!first.TryNormalizeDirection(out var a) || !last.TryNormalizeDirection(out var b))
            throw new ArithmeticException("The endpoint tangent has no direction.");
        var cross = a.Cross(b);
        var denominator = cross.Dot(cross);
        if (denominator < 1e-12)
            throw new ArithmeticException("The endpoint tangents are parallel.");
        var chord = end.OffsetFrom(start);
        var onFirst = start.Along(a, chord.Cross(b).Dot(cross) / denominator);
        var onLast = end.Along(b, chord.Cross(a).Dot(cross) / denominator);
        var middle = new Point3d(double.Lerp(onFirst.X, onLast.X, .5),
            double.Lerp(onFirst.Y, onLast.Y, .5), double.Lerp(onFirst.Z, onLast.Z, .5));
        if (!onFirst.IsFinite || !onLast.IsFinite || !middle.IsFinite)
            throw new ArithmeticException("The tangent intersection is outside the finite range.");
        return middle;
    }

    private static Point3d ProjectArcTangentControl(Point3d control, Point3d endpoint, Vector3d tangent)
    {
        if (!tangent.TryNormalizeDirection(out var unit))
            throw new ArithmeticException("The endpoint tangent has no direction.");
        return endpoint.Along(unit, control.OffsetFrom(endpoint).Dot(unit));
    }
}
