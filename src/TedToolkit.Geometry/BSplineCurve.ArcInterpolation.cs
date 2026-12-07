// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_FitCrvArcs, N_FitArcToEndPtsAndTangents, and ST_CalcCPtsCircle in USD BRep v1.0.2. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>How circular arc interpolation estimates tangents at its samples.</summary>
public enum ArcInterpolationTangentEstimation
{
    /// <summary>Weights the two adjacent chords by changes in direction across four neighboring chords.</summary>
    Akima,

    /// <summary>Uses the derivative of the quadratic interpolant through three neighboring sites.</summary>
    Bessel,
}

public sealed partial class BSplineCurve
{
    private const double ArcInterpolationParallelTolerance = 1e-9;

    /// <summary>Interpolates ordered points with a clamped quadratic spline of circular arcs and straight spans.</summary>
    /// <param name="points">At least two finite samples in traversal order, with distinct adjacent positions.</param>
    /// <param name="curve">The interpolant on [0, 1], or null when a usable control net cannot be formed.</param>
    /// <param name="parameterization">Spacing at arc endpoints, including intermediate joins.</param>
    /// <param name="tangentEstimation">The local estimate used for the sample tangent directions.</param>
    /// <returns>Whether nonzero tangents and a finite interpolating spline can be constructed.</returns>
    /// <remarks>
    /// Neighboring spans join with a common tangent direction. The speed can differ from one side to the other.
    /// Forward collinear samples can share a straight span. A seam shorter than 1e-7 model units uses
    /// wrapped tangent estimation and retains both supplied endpoint positions.
    /// </remarks>
    /// <exception cref="ArgumentException">A sample has a nonfinite coordinate.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameterization or tangent estimator is unsupported.</exception>
    public static bool TryInterpolateCircularArcs(ReadOnlySpan<Point3d> points, [NotNullWhen(true)] out BSplineCurve? curve,
        SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength,
        ArcInterpolationTangentEstimation tangentEstimation = ArcInterpolationTangentEstimation.Akima)
    {
        curve = null;
        if (parameterization is not (SplineInterpolationParameterization.Uniform or
            SplineInterpolationParameterization.ChordLength or SplineInterpolationParameterization.Centripetal))
            throw new ArgumentOutOfRangeException(nameof(parameterization));
        if (tangentEstimation is not (ArcInterpolationTangentEstimation.Akima or ArcInterpolationTangentEstimation.Bessel))
            throw new ArgumentOutOfRangeException(nameof(tangentEstimation));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("All points must be finite.", nameof(points));
        if (points.Length < 2 || 2L * points.Length + 2 > Array.MaxLength ||
            !TryPrepareInterpolationChords(points, out var chords, out var exponent, out var collapsed) || collapsed)
            return false;

        var directions = new Vector3d[points.Length - 1];
        for (var i = 0; i < directions.Length; i++)
            if (!chords[i + 2].TryNormalizeDirection(out directions[i]))
                return false;

        var forwardLine = true;
        for (var i = 1; i < directions.Length && forwardLine; i++)
            forwardLine = AreForwardCollinear(directions[0], directions[i]);
        if (forwardLine)
        {
            var middle = points[0].Midpoint(points[^1]);
            if (middle == points[0] || middle == points[^1])
                return false;
            curve = new(2, [points[0], middle, points[^1]], [0, 0, 0, 1, 1, 1], [1, 1, 1]);
            return true;
        }

        try
        {
            var tangents = tangentEstimation == ArcInterpolationTangentEstimation.Akima
                ? EstimateAkimaTangents(chords, exponent)
                : EstimateBesselTangents(chords, GetInterpolationParameters(points, parameterization, minimumChordLength: 0),
                    HasInterpolationSeam(points));
            if (tangents is null)
                return false;
            curve = InterpolateCircularArcsCore(points, directions, tangents, parameterization);
            return curve is not null;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static Vector3d[]? EstimateBesselTangents(ReadOnlySpan<Vector3d> chords, ReadOnlySpan<double> parameters, bool closed)
    {
        var rates = new Vector3d[parameters.Length - 1];
        for (var i = 0; i < rates.Length; i++)
            rates[i] = chords[i + 2].Divide(parameters[i + 1] - parameters[i]);

        var tangents = new Vector3d[parameters.Length];
        for (var i = 1; i < tangents.Length - 1; i++)
        {
            var fraction = (parameters[i] - parameters[i - 1]) / (parameters[i + 1] - parameters[i - 1]);
            tangents[i] = rates[i - 1].Scale(1 - fraction).Add(rates[i].Scale(fraction));
        }

        if (closed)
            tangents[0] = tangents[^1] = rates[0].Scale(.5).Add(rates[^1].Scale(.5));
        else
        {
            tangents[0] = rates[0].Scale(2).Subtract(tangents[1]);
            tangents[^1] = rates[^1].Scale(2).Subtract(tangents[^2]);
        }

        for (var i = 0; i < tangents.Length; i++)
        {
            if (!tangents[i].TryNormalizeDirection(out var tangent))
                return null;
            tangents[i] = tangent;
        }
        return tangents;
    }

    private static BSplineCurve? InterpolateCircularArcsCore(ReadOnlySpan<Point3d> points,
        ReadOnlySpan<Vector3d> directions, ReadOnlySpan<Vector3d> tangents, SplineInterpolationParameterization parameterization)
    {
        var controls = new List<(Point3d Point, double Weight)> { (points[0], 1) };
        var first = 0;
        for (var i = 1; i < points.Length; i++)
        {
            // Coalesce only forward collinear samples so the reduced line still traverses them in order.
            if (i < points.Length - 1 &&
                AreForwardCollinear(directions[i - 1], directions[i]) &&
                ArcTangentsAlign(directions[i - 1], tangents[first]) &&
                ArcTangentsAlign(directions[i - 1], tangents[i]) &&
                ArcTangentsAlign(directions[i], tangents[i + 1]))
                continue;

            if (!AppendInterpolationBiarc(points[first], tangents[first], points[i], tangents[i], controls, remainingSplits: 8))
                return null;
            first = i;
        }

        var sites = new Point3d[controls.Count / 2 + 1];
        for (var i = 0; i < sites.Length; i++)
            sites[i] = controls[2 * i].Point;
        var parameters = GetInterpolationParameters(sites, parameterization, minimumChordLength: 0);
        var knots = new double[controls.Count + 3];
        for (var i = 1; i < parameters.Length - 1; i++)
            knots[2 * i + 1] = knots[2 * i + 2] = parameters[i];
        knots.AsSpan(controls.Count).Fill(1);
        var pointsOut = new Point3d[controls.Count];
        var weights = new double[controls.Count];
        for (var i = 0; i < controls.Count; i++)
            (pointsOut[i], weights[i]) = controls[i];
        return new(2, pointsOut, knots, weights);
    }

    private static bool AppendInterpolationBiarc(Point3d first, Vector3d start, Point3d last, Vector3d end,
        List<(Point3d Point, double Weight)> controls, int remainingSplits)
    {
        var chord = last.OffsetFrom(first);
        var length = chord.Length;
        if (!(length > 0 && double.IsFinite(length)) || remainingSplits == 0)
            return false;
        var direction = chord.Divide(length);
        var middle = first.Midpoint(last);
        if (ArcTangentsAlign(direction, start) && ArcTangentsAlign(direction, end))
            return AppendInterpolationArc(first, middle, last, controls);

        if (start.Cross(end).Length < ArcInterpolationParallelTolerance)
        {
            if (start.Cross(direction).Length < ArcInterpolationParallelTolerance)
            {
                var axis = Math.Abs(direction.Z) < .9 ? new Vector3d(0, 0, 1) : new Vector3d(1, 0, 0);
                _ = axis.Cross(direction).TryNormalizeDirection(out var normal);
                var split = middle.Along(normal, length * .5);
                var tangent = start.Dot(direction) < 0 && end.Dot(direction) > 0 ? normal.Scale(-1) : normal;
                return AppendInterpolationBiarc(first, start, split, tangent, controls, remainingSplits - 1) &&
                    AppendInterpolationBiarc(split, tangent, last, end, controls, remainingSplits - 1);
            }

            if (start.Dot(end) < 0)
            {
                var center = middle.Along(start, length * .5);
                return AppendInterpolationArc(first, first.Along(start, length * .5), center, controls) &&
                    AppendInterpolationArc(center, last.Along(end, -length * .5), last, controls);
            }

            // Parallel noncollinear tangents require two opposing pairs of arcs.
            var step = length * .25;
            var near = first.Midpoint(middle).Along(start, step);
            var far = middle.Midpoint(last).Along(end, -step);
            return AppendInterpolationArc(first, first.Along(start, step), near, controls) &&
                AppendInterpolationArc(near, middle.Along(start, step), middle, controls) &&
                AppendInterpolationArc(middle, middle.Along(end, -step), far, controls) &&
                AppendInterpolationArc(far, last.Along(end, -step), last, controls);
        }

        var sum = start.Add(end);
        if (Math.Abs(direction.Dot(sum)) < ArcInterpolationParallelTolerance)
        {
            if (!sum.Scale(-1).TryNormalizeDirection(out var tangent))
                return false;
            return AppendInterpolationBiarc(first, start, middle, tangent, controls, remainingSplits - 1) &&
                AppendInterpolationBiarc(middle, tangent, last, end, controls, remainingSplits - 1);
        }

        var handle = GetEqualBiarcHandleLength(direction, length, start, end);
        if (!(handle > 0 && double.IsFinite(handle)))
            return false;
        var left = first.Along(start, handle);
        var right = last.Along(end, -handle);
        var joint = left.Midpoint(right);
        return AppendInterpolationArc(first, left, joint, controls) &&
            AppendInterpolationArc(joint, right, last, controls);
    }

    private static bool AppendInterpolationArc(Point3d start, Point3d handle, Point3d end,
        List<(Point3d Point, double Weight)> controls)
    {
        var firstLength = handle.OffsetFrom(start).Length;
        var lastLength = end.OffsetFrom(handle).Length;
        var chord = end.OffsetFrom(start).Length;
        var scale = Math.Max(firstLength, lastLength);
        var weight = (chord / scale) / (firstLength / scale + lastLength / scale);
        if (!(firstLength > 0 && lastLength > 0 && weight > 0 && double.IsFinite(weight)) ||
            controls.Count > Array.MaxLength - 5)
            return false;
        controls.Add((handle, Math.Min(1, weight)));
        controls.Add((end, 1));
        return true;
    }

    private static bool ArcTangentsAlign(Vector3d chord, Vector3d tangent) =>
        chord.Dot(tangent) > 0 && chord.Cross(tangent).Length < ArcInterpolationParallelTolerance;

    private static bool AreForwardCollinear(Vector3d first, Vector3d second) =>
        first.Dot(second) > 0 && first.Cross(second).Length <= 16 * 2.220446049250313e-16;
}
