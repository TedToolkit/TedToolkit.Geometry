// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvProjectPts, N_ApproxCrvWithPolyline, and N_BezCalcLength in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A projection onto an approximating curve polyline.</summary>
/// <param name="Parameter">The curve parameter interpolated between the endpoints of the polyline leg.</param>
/// <param name="Point">The projected point on the polyline leg.</param>
public readonly record struct CurvePolylineProjection(double Parameter, Point3d Point);

public sealed partial class BSplineCurve
{
    /// <summary>Projects ordered points forward along a polyline approximating the curve.</summary>
    /// <param name="points">Finite points expected to follow the curve in increasing parameter order.</param>
    /// <param name="relativeChordTolerance">The positive, finite chord-height fraction of the estimated curve length.</param>
    /// <returns>One polyline projection per input point, in the same order.</returns>
    /// <remarks>
    /// Each search starts at the leg that accepted the preceding point and uses the first forward leg
    /// that contains the orthogonal projection. The method is intended for samples on or near the curve.
    /// </remarks>
    /// <exception cref="ArgumentException">A point or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A polyline or forward projection cannot be computed.</exception>
    public CurvePolylineProjection[] ProjectOrderedPointsToPolyline(ReadOnlySpan<Point3d> points,
        double relativeChordTolerance = .001)
    {
        if (!(relativeChordTolerance > 0 && double.IsFinite(relativeChordTolerance)))
            throw new ArgumentOutOfRangeException(nameof(relativeChordTolerance));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("The projection points must be finite.", nameof(points));
        if (points.IsEmpty)
            return [];

        var polyline = BuildProjectionPolyline(relativeChordTolerance);
        var results = new CurvePolylineProjection[points.Length];
        var leg = 0;
        for (var i = 0; i < points.Length; i++)
        {
            for (; leg < polyline.Count - 1; leg++)
            {
                var start = polyline[leg];
                var end = polyline[leg + 1];
                var fraction = ProjectPolylineLeg(points[i], start.Point, end.Point, out var projection);
                if (fraction >= 0 && fraction <= 1)
                {
                    results[i] = new(BlendParameter(start.Parameter, end.Parameter, fraction), projection);
                    break;
                }
            }
            if (leg >= polyline.Count - 1)
                throw new ArithmeticException("An ordered sample has no forward polyline projection.");
        }
        return results;
    }

    private List<CurveSample3d> BuildProjectionPolyline(double relativeTolerance)
    {
        var curve = RefinePointQuerySpans(new(DomainStart, DomainEnd));
        var polyline = new List<CurveSample3d>();
        if (Degree == 1)
        {
            for (var i = 0; i < curve._controlPoints.Length; i++)
                polyline.Add(new(curve._knots[i + 1], curve._controlPoints[i]));
            return polyline;
        }

        var pieces = new Stack<ProjectionBezier>();
        var length = 0d;
        for (var i = curve._controlPoints.Length - 1; i >= Degree; i--)
        {
            var start = curve._knots[i];
            var end = curve._knots[i + 1];
            if (start == end)
                continue;
            var controls = new ProjectionControl[Degree + 1];
            for (var j = 0; j <= Degree; j++)
            {
                var index = i - Degree + j;
                controls[j] = new(curve._controlPoints[index], curve._weights.Length == 0 ? 1 : curve._weights[index]);
            }
            pieces.Push(new(start, end, controls));
        }
        foreach (var piece in pieces)
        {
            var error = .02;
            var lengthSum = 0d;
            MeasureProjectionBezier(piece.Controls, ref error, ref lengthSum, 0);
            length += .5 * lengthSum;
        }
        var tolerance = length * relativeTolerance;
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArithmeticException("The projection polyline needs a finite, positive curve length and chord tolerance.");

        var first = pieces.Peek();
        polyline.Add(new(first.Start, first.Controls[0].Point));
        while (pieces.TryPop(out var piece))
        {
            var end = piece.Controls[^1].Point;
            if (ProjectionBezierIsFlat(piece.Controls, tolerance))
            {
                var final = pieces.Count == 0;
                var distance = end.OffsetFrom(polyline[^1].Point).Length;
                if (distance > .01 * tolerance || final && polyline.Count == 1)
                    polyline.Add(new(piece.End, end));
                else if (final)
                    polyline[^1] = new(piece.End, end);
                continue;
            }
            var middle = BlendParameter(piece.Start, piece.End, .5);
            if (!(piece.Start < middle && middle < piece.End))
                throw new ArithmeticException("The projection polyline cannot resolve an additional span.");
            var (left, right) = SplitProjectionBezier(piece.Controls);
            pieces.Push(new(middle, piece.End, right));
            pieces.Push(new(piece.Start, middle, left));
        }
        return polyline;
    }

    private static bool ProjectionBezierIsFlat(ProjectionControl[] controls, double tolerance)
    {
        var start = controls[0].Point;
        var chord = controls[^1].Point.OffsetFrom(start);
        if (!chord.TryNormalizeDirection(out var unit))
            return controls[controls.Length / 2].Point.OffsetFrom(start).Length < tolerance;
        for (var i = 1; i < controls.Length - 1; i++)
        {
            var offset = controls[i].Point.OffsetFrom(start);
            if (offset.Subtract(unit.Scale(offset.Dot(unit))).Length > tolerance)
                return false;
        }
        return true;
    }

    private static void MeasureProjectionBezier(ProjectionControl[] controls, ref double error, ref double lengthSum, int depth)
    {
        if (depth > 20)
            throw new ArithmeticException("The Bézier length estimate did not converge.");
        var upper = 0d;
        for (var i = 1; i < controls.Length; i++)
            upper += controls[i].Point.OffsetFrom(controls[i - 1].Point).Length;
        var lower = controls[^1].Point.OffsetFrom(controls[0].Point).Length;
        var gap = Math.Abs(upper - lower);
        if (!double.IsFinite(gap))
            throw new ArithmeticException("The Bézier length exceeds the finite coordinate range.");
        if (gap <= error)
        {
            lengthSum += upper + lower;
            error = gap;
            return;
        }
        var (left, right) = SplitProjectionBezier(controls);
        var leftError = error / 2;
        MeasureProjectionBezier(left, ref leftError, ref lengthSum, depth + 1);
        var rightError = error - leftError;
        MeasureProjectionBezier(right, ref rightError, ref lengthSum, depth + 1);
        error = leftError + rightError;
    }

    private static (ProjectionControl[] Left, ProjectionControl[] Right) SplitProjectionBezier(ProjectionControl[] controls)
    {
        var left = new ProjectionControl[controls.Length];
        var right = (ProjectionControl[])controls.Clone();
        left[0] = right[0];
        for (var level = 1; level < controls.Length; level++)
        {
            for (var i = 0; i < controls.Length - level; i++)
            {
                var a = right[i];
                var b = right[i + 1];
                var (point, weight) = SplineControlNet.BlendCartesian(a.Point, b.Point, a.Weight, b.Weight, .5, .5, 1);
                right[i] = new(point, weight);
            }
            left[level] = right[0];
        }
        return (left, right);
    }

    private static double ProjectPolylineLeg(Point3d point, Point3d start, Point3d end, out Point3d projection)
    {
        const double tolerance = 1e-7;
        var chord = end.OffsetFrom(start);
        var length = chord.Length;
        if (length < tolerance)
        {
            projection = start.Midpoint(end);
            return 0;
        }

        var fromStart = point.OffsetFrom(start);
        if (fromStart.Length < tolerance)
        {
            projection = start;
            return 0;
        }
        if (point.OffsetFrom(end).Length < tolerance)
        {
            projection = end;
            return 1;
        }
        var distance = fromStart.Dot(chord.Divide(length));
        var fraction = Math.Abs(distance) < tolerance ? 0 : Math.Abs(distance - length) < tolerance ? 1 : distance / length;
        projection = fraction == 0 ? start : fraction == 1 ? end : start.Along(chord, fraction);
        return fraction;
    }

    private readonly record struct ProjectionControl(Point3d Point, double Weight);
    private readonly record struct ProjectionBezier(double Start, double End, ProjectionControl[] Controls);
}
