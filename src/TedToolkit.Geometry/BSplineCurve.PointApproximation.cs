// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmBSplineCurve::ApproximatePoints and the corresponding curve fitting routines in NL_CrvFit.cpp, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Fits a clamped polynomial B-spline to points in traversal order.</summary>
    /// <param name="points">At least five finite points. Successive points must be distinct.</param>
    /// <param name="curve">The resulting spline on [0, 1], or null when the fit is unavailable.</param>
    /// <param name="degree">The positive requested spline degree. Tolerance-based fits require at least degree two.</param>
    /// <param name="tolerance">The optional finite, nonnegative maximum distance from the points to the curve, apart from rounding.</param>
    /// <param name="closed">Whether the curve closes at the first point. The last point may repeat the first.</param>
    /// <param name="startTangent">An optional start direction, or the full derivative for an open fit with a tolerance.</param>
    /// <param name="endTangent">An optional end direction, or the full derivative for an open fit with a tolerance.</param>
    /// <returns>Whether the geometry and number of points permit the requested fit.</returns>
    /// <remarks>
    /// Open fits interpolate both endpoints. Without a tolerance the fit uses chord-length sites
    /// and the native control count. Supplied open directions are scaled by the chord length of the
    /// sample chain. A closed tolerance fit estimates a common first derivative at the seam.
    /// A closed fit without a tolerance uses the supplied end vector, then the start vector, as
    /// the common first derivative. If neither is supplied, it estimates derivatives through degree minus one.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The degree or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">A point or tangent contains a nonfinite component.</exception>
    public static bool TryApproximatePoints(ReadOnlySpan<Point3d> points, [NotNullWhen(true)] out BSplineCurve? curve,
        int degree = 3, double? tolerance = null, bool closed = false, Vector3d? startTangent = null, Vector3d? endTangent = null)
    {
        curve = null;
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(degree);
        if (tolerance is { } bound && !(bound >= 0 && double.IsFinite(bound)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (startTangent is { IsFinite: false })
            throw new ArgumentException("The start tangent must be finite.", nameof(startTangent));
        if (endTangent is { IsFinite: false })
            throw new ArgumentException("The end tangent must be finite.", nameof(endTangent));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("All points must be finite.", nameof(points));

        var optionalCount = (startTangent.HasValue ? 1 : 0) + (endTangent.HasValue ? 1 : 0);
        if (points.Length < 5 + optionalCount || degree >= points.Length || tolerance.HasValue && degree < 2)
            return false;
        if (closed && points[0] != points[^1])
        {
            var loop = new Point3d[checked(points.Length + 1)];
            points.CopyTo(loop);
            loop[^1] = points[0];
            points = loop;
        }
        var length = 0d;
        for (var i = 1; i < points.Length; i++)
        {
            var chord = points[i].OffsetFrom(points[i - 1]).Length;
            if (chord == 0 || !double.IsFinite(chord))
                return false;
            length += chord;
        }

        try
        {
            var sites = GetInterpolationParameters(points, SplineInterpolationParameterization.ChordLength, 0);
            curve = tolerance is { } maximum
                ? ApproximateWithinTolerance(points, sites, degree, maximum, closed, length,
                    closed ? null : startTangent, closed ? null : endTangent)
                : ApproximateAtChordSites(points, sites, degree, points.Length - 4 - optionalCount,
                    closed, length, startTangent, endTangent);
            return curve is not null;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static BSplineCurve? ApproximateAtChordSites(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> sites,
        int degree, int count, bool closed, double length, Vector3d? startTangent, Vector3d? endTangent)
    {
        if (count <= degree)
            return null;
        if (closed)
        {
            var seam = endTangent ?? startTangent;
            var order = seam.HasValue ? 1 : degree - 1;
            if (order >= degree || count < 2 * ((long)order + 1))
                return null;
            var derivatives = new Vector3d[order];
            if (seam is { } vector)
                derivatives[0] = vector;
            else if (order > 0 && !ApproximateSeamLocally(points, sites, degree, count, derivatives))
                return null;
            var knots = ApproximationKnots(sites, count, degree, order, order);
            return SolveApproximation(points, sites, degree, knots, derivatives, derivatives);
        }

        if (!TryScaleDirection(startTangent, length, out var startDerivative) ||
            !TryScaleDirection(endTangent, length, out var endDerivative))
            return null;
        ReadOnlySpan<Vector3d> start = startTangent.HasValue ? [startDerivative] : [];
        ReadOnlySpan<Vector3d> end = endTangent.HasValue ? [endDerivative] : [];
        return SolveApproximation(points, sites, degree, ApproximationKnots(sites, count, degree), start, end);

        static bool TryScaleDirection(Vector3d? direction, double length, out Vector3d derivative)
        {
            derivative = default;
            if (direction is not { } tangent)
                return true;
            if (!tangent.TryNormalizeDirection(out var unit) || !double.IsFinite(length))
                return false;
            derivative = unit.Scale(length);
            return true;
        }
    }

    private static bool ApproximateSeamLocally(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> sites,
        int degree, int count, Span<Vector3d> derivatives)
    {
        var last = points.Length - 1;
        var window = (int)((degree + 1d) * points.Length / count + .5);
        var first = Math.Max(last / 2, last - window);
        var after = Math.Min(last / 2, window);
        var before = last - first;
        var local = new Point3d[before + after + 1];
        var parameters = new double[local.Length];
        points[first..].CopyTo(local);
        points.Slice(1, after).CopyTo(local.AsSpan(before + 1));
        for (var i = 1; i <= before; i++)
            parameters[i] = parameters[i - 1] + (sites[first + i] - sites[first + i - 1]);
        for (var i = 1; i <= after; i++)
            parameters[before + i] = parameters[before + i - 1] + (sites[i] - sites[i - 1]);

        var localCount = 1 + (int)((double)(local.Length - 1) / last * (count - 1) + .5);
        if (localCount <= degree)
            return false;
        var localFit = SolveApproximation(local, parameters, degree, ApproximationKnots(parameters, localCount, degree), [], []);
        if (localFit is null)
            return false;
        localFit.EvaluateDerivatives(parameters[before], derivatives, SplineKnotSide.Left);
        return true;
    }

    private static BSplineCurve? ApproximateWithinTolerance(ReadOnlySpan<Point3d> points, double[] sites,
        int degree, double tolerance, bool closed, double length, Vector3d? startDerivative, Vector3d? endDerivative)
    {
        var coincidence = length * .01;
        var cosine = .001;
        if (closed)
        {
            var seam = EstimateBoundedApproximationSeam(points, degree, tolerance);
            startDerivative = endDerivative = seam;
            var bounds = Bounds3d.Empty;
            foreach (var point in points)
                bounds = bounds.Include(point);
            coincidence = bounds.Size.Length * .0001;
            cosine = .000001;
        }
        ReadOnlySpan<Vector3d> start = startDerivative is { } a ? [a] : [];
        ReadOnlySpan<Vector3d> end = endDerivative is { } b ? [b] : [];
        var parameters = new double[sites.Length];
        var errors = new double[sites.Length];
        for (var initialDegree = 2; initialDegree <= degree; initialDegree++)
        {
            sites.CopyTo(parameters, 0);
            Array.Clear(errors);
            var current = InterpolateCore(points, parameters, initialDegree, start, end);
            for (var p = initialDegree; p <= degree; p++)
            {
                var finalDegree = p == degree;
                current = current.RemoveApproximationKnots(parameters, errors, tolerance,
                    finalDegree ? start.Length : 0, finalDegree ? end.Length : 0,
                    protectBothEnds: !closed && degree == 2);
                if (finalDegree)
                {
                    if (current.FitsApproximationPoints(points, parameters, tolerance))
                        return current;
                    break;
                }

                var count = current._controlPoints.Length + 1;
                if (count > points.Length)
                    break;
                // Increase the end multiplicities while keeping each retained interior knot.
                var knots = new double[count + p + 2];
                current._knots.CopyTo(knots, 1);
                knots[^1] = current.DomainEnd;
                var elevatedFit = SolveApproximation(points, parameters, p + 1, knots, start, end);
                if (elevatedFit is null ||
                    !elevatedFit.AdjustApproximationSites(points, parameters, errors, tolerance, coincidence, cosine, closed))
                    break;
                current = elevatedFit;
            }
        }
        return null;
    }

    private static Vector3d EstimateBoundedApproximationSeam(ReadOnlySpan<Point3d> points, int degree, double tolerance)
    {
        var last = points.Length - 1;
        var middle = last / 2;
        var rotated = new Point3d[points.Length];
        for (var i = 0; i <= last; i++)
            rotated[i] = points[(middle + i) % last];
        var parameters = GetInterpolationParameters(rotated, SplineInterpolationParameterization.ChordLength, 0);
        var seed = InterpolateCore(rotated, parameters, degree, [], []);
        var compact = seed.RemoveApproximationKnots(parameters, new double[parameters.Length], tolerance, 0, 0);
        var fit = SolveApproximation(rotated, parameters, degree, compact._knots, [], []) ?? compact;
        return fit.EvaluateWithDerivative(parameters[last - middle], SplineKnotSide.Left).Derivative;
    }

    private bool AdjustApproximationSites(ReadOnlySpan<Point3d> points, Span<double> parameters, Span<double> errors,
        double tolerance, double coincidence, double cosine, bool closed)
    {
        for (var i = 1; i < points.Length - 1; i++)
        {
            var parameter = parameters[i];
            var (nearest, distance) = FindApproximationFoot(points[i], parameter, coincidence, cosine, closed);
            if (parameters[i - 1] < nearest && nearest < parameters[i + 1])
                parameters[i] = nearest;
            else
                distance = points[i].OffsetFrom(Evaluate(parameter)).Length;
            if (!(distance <= tolerance))
                return false;
            errors[i] = distance;
        }
        return true;
    }

    private (double Parameter, double Distance) FindApproximationFoot(Point3d target, double seed,
        double coincidence, double cosine, bool closed)
    {
        // The chord-site correction stops at a point, angular, or parameter-step tolerance.
        // Its best iterate supplies the sample error used in the next knot-removal pass.
        var bestParameter = seed;
        var bestDistance = double.PositiveInfinity;
        var parameter = seed;
        Span<Vector3d> derivatives = stackalloc Vector3d[2];
        for (var iteration = 0; iteration < 50; iteration++)
        {
            var point = EvaluateDerivatives(parameter, derivatives, SplineKnotSide.Left);
            var gap = point.OffsetFrom(target);
            var distance = gap.Length;
            if (distance < bestDistance)
                (bestParameter, bestDistance) = (parameter, distance);
            if (distance <= coincidence)
                break;

            var tangent = derivatives[0];
            var speed = tangent.Length;
            var slope = tangent.Dot(gap);
            if (distance == bestDistance && Math.Abs(slope) / (speed * distance) <= cosine)
                break;
            var curvature = tangent.LengthSquared + derivatives[1].Dot(gap);
            var next = parameter - slope / curvature;
            if (!double.IsFinite(next))
                break;
            if (closed && (next is < 0 or > 1) && (next is > -100 and < 101))
                next = next < 0 ? next - Math.Floor(next) : next - Math.Ceiling(next) + 1;
            else
                next = Math.Clamp(next, 0, 1);
            if (parameter == next || distance == bestDistance && Math.Abs(next - parameter) * speed <= coincidence)
                break;
            parameter = next;
        }
        return (bestParameter, bestDistance);
    }

    private bool FitsApproximationPoints(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> sites, double tolerance)
    {
        var magnitude = 0d;
        foreach (var control in _controlPoints)
            magnitude = Math.Max(magnitude, control.MaximumMagnitude);
        var slack = 64 * PointQueryRoundoff * magnitude;
        for (var i = 0; i < points.Length; i++)
            if (!(points[i].OffsetFrom(Evaluate(sites[i])).Length <= tolerance + slack) &&
                !(ClosestRefitFoot(points[i]).Distance <= tolerance + slack))
                return false;
        return true;
    }
}
