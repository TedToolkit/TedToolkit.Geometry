// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts set_intersection_curve_through_point in nurbs/b_spline_curve_n_lib.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Locally edits a piecewise polynomial Bézier cubic intersection curve to pass through a point.</summary>
    /// <param name="point">The finite point to interpolate.</param>
    /// <param name="parameter">The finite proposed station. A station beyond the domain edits the nearer end span.</param>
    /// <param name="curve">The edited curve on success, or this curve on failure.</param>
    /// <param name="actualParameter">The station used for interpolation. The edit can reuse an end knot.</param>
    /// <param name="tangent">The prescribed tangent direction, or null to use the current direction.</param>
    /// <param name="minimumSpanFraction">The finite fraction of the original span used to avoid creating a short span.</param>
    /// <returns>True if the curve admits the local cubic edit.</returns>
    /// <remarks>The active domain is retained. The edit replaces the affected cubic controls.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The point, parameter, tangent, or span fraction is invalid.</exception>
    public bool TrySetIntersectionThroughPoint(Point3d point, double parameter, out BSplineCurve curve,
        out double actualParameter, Vector3d? tangent = null, double minimumSpanFraction = .001)
    {
        ValidateIntersectionEdit(point, parameter, tangent, minimumSpanFraction);
        curve = this;
        actualParameter = parameter;
        if (!TryPlanIntersectionEdit(point, parameter, tangent, minimumSpanFraction, out var edit))
            return false;
        if (!TryApplyIntersectionEdit(edit, edit.Stations, out curve))
            return false;
        actualParameter = edit.Parameter;
        return true;
    }

    internal static void ValidateIntersectionEdit(Point3d point, double parameter, Vector3d? tangent, double minimumSpanFraction)
    {
        if (!point.IsFinite)
            throw new ArgumentOutOfRangeException(nameof(point));
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (tangent is { } direction && !direction.TryNormalizeDirection(out _))
            throw new ArgumentOutOfRangeException(nameof(tangent));
        if (!(minimumSpanFraction >= 0 && minimumSpanFraction < .5))
            throw new ArgumentOutOfRangeException(nameof(minimumSpanFraction));
    }

    internal bool TryPlanIntersectionEdit(Point3d point, double parameter, Vector3d? tangent, double spanFraction,
        out IntersectionCurveEdit edit)
    {
        edit = default;
        if (Degree != 3 || (_controlPoints.Length - 1) % 3 != 0 || !HasIntersectionEditPolynomialWeights())
            return false;
        var ends = new double[(_controlPoints.Length - 1) / 3 + 1];
        for (var i = 0; i < ends.Length; i++)
        {
            var j = 3 * i;
            var end = _knots[j + 3];
            if (_knots[j + 1] != end || _knots[j + 2] != end || i > 0 && !(end > ends[i - 1]))
                return false;
            ends[i] = end;
        }
        if (_knots[0] != ends[0] || _knots[^1] != ends[^1])
            return false;

        try
        {
            return TryReadWindow(ends, point, parameter, tangent, spanFraction, out edit);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private bool TryReadWindow(double[] ends, Point3d point, double parameter, Vector3d? tangent, double spanFraction,
        out IntersectionCurveEdit edit)
    {
        edit = default;
        var index = Array.BinarySearch(ends, parameter);
        var nearSpan = Math.Clamp(index >= 0 ? index - 1 : ~index - 1, 0, ends.Length - 2);
        var lo = ends[nearSpan];
        var hi = ends[nearSpan + 1];
        var width = hi - lo;
        if (!double.IsFinite(width))
            return false;
        var low = Math.Abs(parameter - lo) < Math.Abs(parameter - hi);
        var edge = low ? lo : hi;
        var length = 0d;
        var previous = Evaluate(lo, SplineKnotSide.Right);
        for (var i = 1; i <= 5; i++)
        {
            var next = Evaluate(double.Lerp(lo, hi, i / 5d), SplineKnotSide.Left);
            length += next.OffsetFrom(previous).Length;
            previous = next;
        }
        var endJet = EvaluateJet(edge, SplineKnotSide.Left);
        var outward = NormalizeIntersectionTangent(endJet.FirstDerivative).Scale(low ? -1 : 1);
        var projection = point.OffsetFrom(endJet.Position).Dot(outward);
        var reuse = Math.Abs(parameter - edge) / width < spanFraction &&
            projection > -.01 * length && projection < .01;

        var first = nearSpan;
        var oldSpans = 1;
        var actual = parameter;
        var scaleA = 1d;
        var scaleB = 1d;
        var middle = (double?)parameter;
        var targetIndex = 1;
        double? retainedEnd = null;
        if (reuse && edge == DomainStart)
        {
            actual = lo;
            middle = null;
            targetIndex = 0;
            scaleA = (length - projection) / length;
        }
        else if (reuse && edge == DomainEnd)
        {
            actual = hi;
            middle = null;
            scaleA = (length + projection) / length;
        }
        else if (parameter < DomainStart || parameter > DomainEnd)
        {
            var atStart = parameter < DomainStart;
            var outside = atStart ? lo - parameter : parameter - hi;
            var fraction = 1 / (1 + width / outside);
            actual = atStart ? lo : hi;
            middle = atStart ? double.Lerp(lo, hi, fraction) : double.Lerp(hi, lo, fraction);
            targetIndex = atStart ? 0 : 2;
            retainedEnd = actual;
            if (atStart)
                scaleA = (middle.Value - lo) / (hi - middle.Value);
            else
                scaleB = (hi - middle.Value) / (middle.Value - lo);
        }
        else if (reuse)
        {
            first = low ? nearSpan - 1 : nearSpan;
            oldSpans = 2;
            lo = ends[first];
            hi = ends[first + 2];
            var knot = ends[first + 1];
            scaleA = (parameter - lo) / (knot - lo);
            scaleB = (hi - parameter) / (hi - knot);
        }
        else
        {
            scaleA = (parameter - lo) / width;
            scaleB = (hi - parameter) / width;
        }

        if (!(scaleA > 0 && scaleB > 0 && double.IsFinite(scaleA) && double.IsFinite(scaleB)) ||
            middle is { } knotValue && !(lo < knotValue && knotValue < hi))
            return false;
        var oldSide = actual == DomainStart ? SplineKnotSide.Right : SplineKnotSide.Left;
        var edited = new IntersectionEditStation(point,
            NormalizeIntersectionTangent(tangent ?? EvaluateJet(actual, oldSide).FirstDerivative), actual, oldSide);
        var from = targetIndex == 0 ? edited : Read(lo, SplineKnotSide.Right);
        var to = targetIndex == (middle.HasValue ? 2 : 1) ? edited : Read(hi, SplineKnotSide.Left);
        IntersectionEditStation[] stations = middle.HasValue
            ? [from, retainedEnd is { } old ? Read(old, targetIndex == 0 ? SplineKnotSide.Right : SplineKnotSide.Left) : edited, to]
            : [from, to];
        edit = new(first, oldSpans, middle, actual, targetIndex, scaleA, scaleB, stations);
        return true;

        IntersectionEditStation Read(double t, SplineKnotSide side)
        {
            var jet = EvaluateJet(t, side);
            return new(jet.Position, NormalizeIntersectionTangent(jet.FirstDerivative), t, side);
        }
    }

    internal bool TryApplyIntersectionEdit(IntersectionCurveEdit edit, ReadOnlySpan<IntersectionEditStation> stations,
        out BSplineCurve curve)
    {
        curve = this;
        if (!HasIntersectionEditPolynomialWeights())
            return false;
        var first = 3 * edit.FirstSpan;
        var last = first + 3 * edit.OldSpans;
        var shift = 3 * (stations.Length - 1 - edit.OldSpans);
        var points = new Point3d[_controlPoints.Length + shift];
        var knots = new double[_knots.Length + shift];
        _controlPoints.AsSpan(0, first).CopyTo(points);
        _controlPoints.AsSpan(last + 1).CopyTo(points.AsSpan(last + shift + 1));
        _knots.AsSpan(0, first + 4).CopyTo(knots);
        _knots.AsSpan(last + 1).CopyTo(knots.AsSpan(last + shift + 1));
        if (edit.Middle is { } middle)
            knots.AsSpan(first + 4, 3).Fill(middle);

        var nextReference = edit.OldSpans == 1 ? first : first + 3;
        var a = _controlPoints[first + 1].OffsetFrom(_controlPoints[first]).Length * edit.ScaleA;
        var b = _controlPoints[nextReference + 1].OffsetFrom(_controlPoints[nextReference]).Length * edit.ScaleB;
        Write(first, stations[0], stations[1], a);
        if (stations.Length == 3)
            Write(first + 3, stations[1], stations[2], b);
        foreach (var p in points.AsSpan(first, last + shift - first + 1))
            if (!p.IsFinite)
                return false;

        curve = new(3, points, knots);
        return true;

        void Write(int offset, IntersectionEditStation start, IntersectionEditStation end, double handle)
        {
            points[offset] = start.Point;
            points[offset + 1] = start.Point.Along(start.Tangent, handle);
            points[offset + 2] = end.Point.Along(end.Tangent, -handle);
            points[offset + 3] = end.Point;
        }
    }

    private bool HasIntersectionEditPolynomialWeights()
    {
        foreach (var weight in _weights)
            if (weight != _weights[0])
                return false;
        return true;
    }

    private static Vector3d NormalizeIntersectionTangent(Vector3d tangent) =>
        tangent.TryNormalizeDirection(out var unit) ? unit : new(0, 0, 1);

    internal readonly record struct IntersectionEditStation(Point3d Point, Vector3d Tangent, double OriginalParameter,
        SplineKnotSide Side);

    internal readonly record struct IntersectionCurveEdit(int FirstSpan, int OldSpans, double? Middle, double Parameter,
        int TargetIndex, double ScaleA, double ScaleB, IntersectionEditStation[] Stations);
}
