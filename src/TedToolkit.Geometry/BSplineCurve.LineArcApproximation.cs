// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvSplitIntoLinesAndArcs, N_ApproxContinuousCrvWithArcs, and N_FitArcToEndPtsAndTangents.

namespace TedToolkit.Geometry;

/// <summary>One approximation piece with its corresponding source parameter interval.</summary>
/// <param name="SourceInterval">The corresponding interval in the original spline parameterization.</param>
/// <param name="Geometry">The oriented line segment or circular arc, with its native analytic parameterization.</param>
/// <param name="StartsChain">Whether this piece begins a sequence after a position break, or begins the fit.</param>
public readonly record struct LineArcFitPiece(ParameterInterval SourceInterval, ICurve3d Geometry, bool StartsChain);

public sealed partial class BSplineCurve
{
    private const double FitTangentTolerance = 1e-7;

    /// <summary>Approximates this spline with ordered lines and circular arcs.</summary>
    /// <param name="pieces">The verified pieces on success, otherwise an empty array.</param>
    /// <param name="tolerance">The positive sampled deviation limit for lines, in model units.</param>
    /// <param name="arcTolerance">The positive sampled deviation limit for arcs. Null uses <paramref name="tolerance"/>.</param>
    /// <param name="maximumPieces">The largest allowed number of output pieces.</param>
    /// <remarks>
    /// The fit splits at position breaks and repeated knots with undefined tangents or a turn over one degree.
    /// Biarcs join with aligned tangents.
    /// Source intervals record correspondence and have parameter units independent of the fitted primitives.
    /// The two-sided deviation checks use a source tessellation and samples on the fitted pieces.
    /// </remarks>
    /// <returns>False for invalid or degenerate input, or a fit outside the subdivision or numerical limits.</returns>
    public bool TryApproximateWithLinesAndArcs(out LineArcFitPiece[] pieces, double tolerance = .001,
        double? arcTolerance = null, int maximumPieces = 4096)
    {
        pieces = [];
        var circularTolerance = arcTolerance ?? tolerance;
        if (!(tolerance > 0 && double.IsFinite(tolerance) && circularTolerance > 0 && double.IsFinite(circularTolerance)) ||
            maximumPieces <= 0 || maximumPieces > Array.MaxLength || IsDegenerateForLineArcFit())
            return false;

        try
        {
            if (Degree == 1 && _controlPoints.Length == 2)
            {
                if (!LineSegment3d.TryCreate(Evaluate(DomainStart), Evaluate(DomainEnd), out var segment))
                    return false;
                pieces = [new(new(DomainStart, DomainEnd), segment, true)];
                return true;
            }

            var output = new List<LineArcFitPiece>();
            var work = new Stack<LineArcWork>();
            var cuts = FindFitCuts();
            if (cuts.Count - 1 > maximumPieces)
                return false;
            for (var i = cuts.Count - 1; i > 0; i--)
                work.Push(new(cuts[i - 1].Parameter, cuts[i].Parameter, cuts[i - 1].StartsChain, true, true));

            // Reserve part of the tolerance for the polyline approximation used in the reverse check.
            var sampling = new CurveTessellationOptions(ChordHeight: Math.Max(double.Epsilon, Math.Min(tolerance, circularTolerance) * .2),
                MinimumSegments: 16);
            while (work.TryPop(out var current))
            {
                var interval = ParameterInterval.FromEndpoints(current.Start, current.End);
                var trace = this.Tessellate(sampling, interval);
                var first = trace[0].Point;
                var last = trace[^1].Point;
                var startDirection = FitDirection(trace, atStart: true);
                var endDirection = FitDirection(trace, atStart: false);
                var line = new LineSegment3d(first, last);
                var emptySpan = first == last && trace.All(sample => sample.Point == first);
                if (emptySpan || (first != last &&
                    (current.FreeStart || TangentsAgree(last.OffsetFrom(first), startDirection)) &&
                    (current.FreeEnd || TangentsAgree(last.OffsetFrom(first), endDirection)) &&
                    FitsTrace(line, trace, tolerance)))
                {
                    output.Add(new(interval, line, current.StartsChain));
                }
                else if (TryFitSingleArc(trace, startDirection, endDirection, out var arc) &&
                         FitsTrace(arc, trace, circularTolerance))
                {
                    output.Add(new(interval, arc, current.StartsChain));
                }
                else if (TryFitBiarc(trace, startDirection, endDirection, tolerance, circularTolerance,
                             out var left, out var right, out var split))
                {
                    output.Add(new(new(current.Start, split), left, current.StartsChain));
                    output.Add(new(new(split, current.End), right, false));
                }
                else
                {
                    var middle = current.Start + (current.End - current.Start) * .5;
                    if (!(current.Start < middle && middle < current.End))
                        return false;
                    work.Push(new(middle, current.End, false, false, current.FreeEnd));
                    work.Push(new(current.Start, middle, current.StartsChain, current.FreeStart, false));
                }
                if (output.Count + (long)work.Count > maximumPieces)
                    return false;
            }
            pieces = [.. output];
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private List<(double Parameter, bool StartsChain)> FindFitCuts()
    {
        var cuts = new List<(double Parameter, bool StartsChain)> { (DomainStart, true) };
        for (var i = Degree + 1; i < _controlPoints.Length;)
        {
            var parameter = _knots[i];
            var last = i + 1;
            while (last < _controlPoints.Length && _knots[last] == parameter)
                last++;
            if (DomainStart < parameter && parameter < DomainEnd && last - i >= Degree)
            {
                var (left, before) = EvaluateWithDerivative(parameter, SplineKnotSide.Left);
                var (right, after) = EvaluateWithDerivative(parameter, SplineKnotSide.Right);
                var positionBreak = last - i > Degree && left != right;
                if (positionBreak || !TangentsAgree(before, after, Math.PI / 180))
                    cuts.Add((parameter, positionBreak));
            }
            i = last;
        }
        cuts.Add((DomainEnd, false));
        return cuts;
    }

    private bool IsDegenerateForLineArcFit()
    {
        var bounds = new Bounds3d(_controlPoints[0]);
        foreach (var point in _controlPoints)
            bounds = bounds.Include(point);
        return bounds.MaximumLength < Math.Max(1e-5, 1e-12 * (1 + bounds.MaximumMagnitude));
    }

    private static Vector3d FitDirection(ReadOnlySpan<CurveTessellationSample> trace, bool atStart)
    {
        var boundary = atStart ? trace[0] : trace[^1];
        if (boundary.Derivative.TryNormalizeDirection(out var direction))
            return direction;
        for (var i = 1; i < trace.Length; i++)
        {
            var point = trace[atStart ? i : trace.Length - 1 - i].Point;
            var chord = atStart ? point.OffsetFrom(boundary.Point) : boundary.Point.OffsetFrom(point);
            if (chord.TryNormalizeDirection(out direction))
                return direction;
        }
        return default;
    }

    private static bool TryFitSingleArc(ReadOnlySpan<CurveTessellationSample> trace, Vector3d start, Vector3d end,
        out CircularArc3d arc)
    {
        var first = trace[0].Point;
        var last = trace[^1].Point;
        if (first != last)
            return CircularArc3d.TryCreateFromStartTangent(first, start, last, out arc, out _) &&
                TangentsAgree(arc.Circle.EvaluateAngularJet(arc.EndAngleRadians).FirstDerivative, end);
        arc = default;
        if (trace.Length < 4 ||
            !Circle3d.TryCreateThroughPoints(first, trace[trace.Length / 3].Point, trace[2 * trace.Length / 3].Point, out var circle) ||
            !TangentsAgree(circle.Frame.YAxis, start) || !TangentsAgree(circle.Frame.YAxis, end))
            return false;
        arc = new(circle, 0, Math.Tau);
        return true;
    }

    private bool TryFitBiarc(CurveTessellationSample[] trace, Vector3d start, Vector3d end, double lineTolerance,
        double arcTolerance, out ICurve3d left, out ICurve3d right, out double split)
    {
        left = right = default(LineSegment3d);
        split = 0;
        var first = trace[0].Point;
        var last = trace[^1].Point;
        var chord = last.OffsetFrom(first);
        var length = chord.Length;
        if (!(length > 0 && double.IsFinite(length)) || start == default || end == default)
            return false;

        // Solve the equal tangent-distance biarc in units of the chord length.
        var tangentSum = start.Add(end);
        var distance = GetEqualBiarcHandleLength(chord.Divide(length), length, start, end);
        if (!(distance > 0 && double.IsFinite(distance)))
            return false;
        var middle = first.Midpoint(last).Along(start.Subtract(end), distance * .5);
        if (!middle.IsFinite || !chord.Subtract(tangentSum.Scale(distance)).TryNormalizeDirection(out var joint) ||
            !TryFitTangentPiece(first, start, middle, joint, out left) ||
            !TryFitTangentPiece(middle, joint, last, end, out right))
            return false;

        var (index, fraction, _) = ClosestTracePoint(trace, middle);
        split = trace[index].Parameter + fraction * (trace[index + 1].Parameter - trace[index].Parameter);
        if (!(trace[0].Parameter < split && split < trace[^1].Parameter))
            return false;
        if (split == trace[index + 1].Parameter)
            index++;
        if (split != trace[index].Parameter)
        {
            var expanded = new CurveTessellationSample[trace.Length + 1];
            trace.AsSpan(0, index + 1).CopyTo(expanded);
            trace.AsSpan(index + 1).CopyTo(expanded.AsSpan(index + 2));
            var (point, derivative) = EvaluateWithDerivative(split);
            expanded[++index] = new(split, point, derivative, false);
            trace = expanded;
        }
        return FitsTrace(left, trace.AsSpan(0, index + 1), left is LineSegment3d ? lineTolerance : arcTolerance) &&
            FitsTrace(right, trace.AsSpan(index), right is LineSegment3d ? lineTolerance : arcTolerance);
    }

    private static double GetEqualBiarcHandleLength(Vector3d chordDirection, double chordLength,
        Vector3d start, Vector3d end)
    {
        var a = start.Subtract(end).LengthSquared;
        var b = chordDirection.Dot(start.Add(end));
        var root = double.Hypot(b, Math.Sqrt(a));
        return chordLength * (b >= 0 ? 1 / (root + b) : (root - b) / a);
    }

    private static bool TryFitTangentPiece(Point3d first, Vector3d start, Point3d last, Vector3d end, out ICurve3d piece)
    {
        var chord = last.OffsetFrom(first);
        piece = new LineSegment3d(first, last);
        if (TangentsAgree(chord, start) && TangentsAgree(chord, end))
            return true;
        if (!CircularArc3d.TryCreateFromStartTangent(first, start, last, out var arc, out _) ||
            !TangentsAgree(arc.Circle.EvaluateAngularJet(arc.EndAngleRadians).FirstDerivative, end))
            return false;
        piece = arc;
        return true;
    }

    private static bool FitsTrace(ICurve3d geometry, ReadOnlySpan<CurveTessellationSample> trace, double tolerance)
    {
        var limit = .75 * tolerance;
        foreach (var sample in trace)
        {
            var distance = geometry is LineSegment3d line ? line.ClosestPointTo(sample.Point).Distance
                : ((CircularArc3d)geometry).ClosestPointTo(sample.Point).Distance;
            if (!(distance <= limit))
                return false;
        }

        const int intervals = 32;
        for (var i = 0; i <= intervals; i++)
        {
            var t = i / (double)intervals;
            var nativeParameter = t == 1 ? geometry.DomainEnd : geometry.DomainStart + t * (geometry.DomainEnd - geometry.DomainStart);
            var point = geometry.EvaluateJet(nativeParameter, SplineKnotSide.Right).Position;
            if (!(ClosestTracePoint(trace, point).Distance <= limit))
                return false;
        }
        return true;
    }

    private static (int Index, double Fraction, double Distance) ClosestTracePoint(ReadOnlySpan<CurveTessellationSample> trace, Point3d point)
    {
        var best = double.PositiveInfinity;
        var index = 0;
        var parameter = 0d;
        for (var i = 0; i + 1 < trace.Length; i++)
        {
            var line = new LineSegment3d(trace[i].Point, trace[i + 1].Point);
            var nearest = line.ClosestPointTo(point);
            if (nearest.Distance < best)
                (index, parameter, best) = (i, nearest.Parameter, nearest.Distance);
        }
        return (index, parameter, best);
    }

    private static bool TangentsAgree(Vector3d first, Vector3d last, double tolerance = FitTangentTolerance) =>
        first.TryNormalizeDirection(out var a) && last.TryNormalizeDirection(out var b) &&
        Math.Atan2(a.Cross(b).Length, a.Dot(b)) <= tolerance;

    private readonly record struct LineArcWork(double Start, double End, bool StartsChain, bool FreeStart, bool FreeEnd);
}
