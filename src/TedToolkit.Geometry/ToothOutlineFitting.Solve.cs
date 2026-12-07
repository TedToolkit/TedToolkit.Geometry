// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the adaptive least-squares fit in solidcore/src/teeth/fit.rs.

using static TedToolkit.Geometry.ToothCurveSampling;

namespace TedToolkit.Geometry;

public static partial class ToothOutlineFitting
{
    private const int MaximumWorkingPoints = 3_000;
    private const int MaximumFitControls = 200;

    private readonly record struct Datum(double Parameter, Point2d Point, double Weight, double Chord);
    private readonly record struct Solved(Point2d[] Controls, double StartDistance, double EndDistance);
    private readonly record struct CurveFit(FitCurveData Curve, double[] Starts, double Bound);
    private readonly record struct ControlSlot(Point2d Origin, Vector2d? Direction, int Unknown);

    private sealed class FitCurveData(int degree, double[] knots, Point2d[] controls)
    {
        public int Degree { get; } = degree;
        public double[] Knots { get; } = knots;
        public ToothSplineCurve Planar { get; } = new(degree, controls, knots);
        public BSplineCurve Spatial { get; } = ToothSectionPiece.LiftSpline(degree, controls, knots);

        public Point2d Evaluate(double parameter)
        {
            var p = Spatial.Evaluate(parameter, SplineKnotSide.Left);
            return new(p.X, p.Y);
        }

        public (double Distance, double Parameter) Foot(Point2d point, double parameter)
        {
            var u = Math.Clamp(parameter, 0, 1);
            var (p, d) = Spatial.EvaluateWithDerivative(u, SplineKnotSide.Left);
            var best = Distance(point, new(p.X, p.Y));
            var bestU = u;
            for (var i = 0; i < 6; i++)
            {
                var length = d.X * d.X + d.Y * d.Y;
                if (!(length > 0))
                    break;
                var along = (p.X - point.X) * d.X + (p.Y - point.Y) * d.Y;
                var next = Math.Clamp(u - along / length, 0, 1);
                if (Math.Abs(next - u) < 1e-13)
                    break;
                (p, d) = Spatial.EvaluateWithDerivative(next, SplineKnotSide.Left);
                var off = Distance(point, new(p.X, p.Y));
                if (off < best)
                    (best, bestU) = (off, next);
                u = next;
            }
            return (best, bestU);
        }
    }

    private static CurveFit FitCurve(Point2d[] points, double allowance, int degree,
        (Vector2d? Start, Vector2d? End) directions, bool symmetric)
    {
        var (data, chordParameters) = GetData(points);
        var source = symmetric
            ? data.Concat(data.Reverse().Select(d => d with { Parameter = 1 - d.Parameter, Point = Mirror(d.Point), Chord = 1 - d.Chord }))
                .OrderBy(d => d.Parameter).ToArray()
            : data;
        var byChords = Thin(source);
        var working = byChords.ToList();
        var checkData = Thin(data);
        var checkPoints = checkData.Select(d => d.Point).ToArray();
        var checkChords = checkData.Select(d => d.Chord).ToArray();
        var checkParameters = (double[])checkChords.Clone();
        var want = degree + 2;
        var inner = degree == 2 && directions.Start.HasValue && directions.End.HasValue ? 1 : 0;
        var knots = InitialKnots(degree, inner);
        working = Fill(working, source, degree, knots, want);
        for (var iteration = 0; iteration <= MaximumFitControls; iteration++)
        {
            var chords = Fill(byChords.ToList(), source, degree, knots, want);
            if (!Interlaced(degree, knots, working))
            {
                working = chords.ToList();
                if (!Interlaced(degree, knots, working))
                    throw new ToothFitException(ToothFitRefusal.FitNotSolvable);
            }
            var solved = Solve(degree, knots, working, points[0], points[^1], directions);
            solved = Correct(degree, knots, chords, ref working, solved, points[0], points[^1], directions);
            if (symmetric)
                solved = Symmetrize(solved, directions);
            var curve = new FitCurveData(degree, knots, solved.Controls);
            var bySpan = new double[solved.Controls.Length];
            if (!(solved.StartDistance > 0))
                bySpan[degree] = double.PositiveInfinity;
            else if (!(solved.EndDistance > 0))
                bySpan[^1] = double.PositiveInfinity;
            else
            {
                for (var i = 0; i < checkParameters.Length; i++)
                    if (checkParameters[i] is > 0 and < 1)
                        checkParameters[i] = curve.Foot(checkPoints[i], checkParameters[i]).Parameter;
                var error = Measure(curve, checkPoints, checkParameters, bySpan);
                if (error <= allowance)
                {
                    var starts = Carry(chordParameters, checkChords, checkParameters);
                    var bound = Certify(curve, points, starts, allowance, out var provedSpans);
                    if (bound <= allowance)
                        return new(curve, starts, bound);
                    for (var i = 0; i < bySpan.Length; i++)
                        bySpan[i] = Math.Max(bySpan[i], provedSpans[i]);
                }
            }

            if (solved.Controls.Length + (symmetric ? 2 : 1) > MaximumFitControls)
                break;
            var score = double.NegativeInfinity;
            var midpoint = 0d;
            for (var i = degree; i < bySpan.Length; i++)
            {
                if (!(bySpan[i] > allowance && knots[i] < knots[i + 1]))
                    continue;
                var weighted = bySpan[i] * Math.Sqrt(knots[i + 1] - knots[i]);
                if (weighted >= score)
                    (score, midpoint) = (weighted, .5 * (knots[i] + knots[i + 1]));
            }
            if (!(midpoint is > 0 and < 1) || knots.Contains(midpoint))
                break;
            knots = symmetric && Math.Abs(midpoint - .5) > 1e-12
                ? [.. knots.Concat([midpoint, 1 - midpoint]).Order()]
                : [.. knots.Append(midpoint).Order()];
            working = Fill(working, source, degree, knots, want);
        }
        throw new ToothFitException(ToothFitRefusal.TooManyControlPoints);
    }

    private static Solved Symmetrize(Solved fit, (Vector2d? Start, Vector2d? End) directions)
    {
        var controls = fit.Controls;
        var reverse = controls.Reverse().Select(Mirror).ToArray();
        for (var i = 1; i + 1 < controls.Length; i++)
            controls[i] = new(.5 * (controls[i].X + reverse[i].X), .5 * (controls[i].Y + reverse[i].Y));
        if (directions is ({ } start, { } end))
        {
            var along = .5 * (fit.StartDistance + fit.EndDistance);
            controls[1] = controls[0].Along(start, along);
            controls[^2] = controls[^1].Along(end, -along);
            return fit with { StartDistance = along, EndDistance = along };
        }
        return fit;
    }

    private static double Measure(FitCurveData curve, Point2d[] points, double[] parameters, double[] spans)
    {
        var feet = new double[parameters.Length];
        var worst = 0d;
        for (var i = 0; i < feet.Length; i++)
        {
            var foot = curve.Foot(points[i], parameters[i]);
            feet[i] = foot.Parameter;
            Note(foot.Distance, foot.Parameter);
        }
        for (var i = 0; i + 1 < points.Length; i++)
        {
            var a = points[i];
            var b = points[i + 1];
            var middle = .5 * (feet[i] + feet[i + 1]);
            Note(curve.Foot(new(.5 * (a.X + b.X), .5 * (a.Y + b.Y)), middle).Distance, middle);
            ToChords(middle);
            var from = Math.Min(feet[i], feet[i + 1]);
            var to = Math.Max(feet[i], feet[i + 1]);
            for (var j = SpanOf(curve.Degree, curve.Knots, from) + 1; j < curve.Knots.Length && curve.Knots[j] < to; j++)
            {
                var knot = curve.Knots[j];
                if (!(knot > from))
                    continue;
                ToChords(.5 * (from + knot));
                ToChords(knot);
                from = knot;
            }
            if (to > from)
                ToChords(.5 * (from + to));

            void ToChords(double u)
            {
                var p = curve.Evaluate(u);
                var distance = DistanceToChord(p, a, b);
                if (i > 0)
                    distance = Math.Min(distance, DistanceToChord(p, points[i - 1], a));
                if (i + 2 < points.Length)
                    distance = Math.Min(distance, DistanceToChord(p, b, points[i + 2]));
                Note(distance, u);
            }
        }
        return worst;

        void Note(double distance, double parameter)
        {
            var span = SpanOf(curve.Degree, curve.Knots, parameter);
            var bound = double.IsNaN(distance) ? double.PositiveInfinity : distance;
            spans[span] = Math.Max(spans[span], bound);
            worst = Math.Max(worst, bound);
        }
    }

    private static Solved Correct(int degree, double[] knots, IReadOnlyList<Datum> chords, ref List<Datum> working, Solved solved,
        Point2d first, Point2d last, (Vector2d? Start, Vector2d? End) directions)
    {
        for (var correction = 0; correction < 2; correction++)
        {
            var spline = new FitCurveData(degree, knots, solved.Controls);
            var moved = working.Select(d => d.Parameter is > 0 and < 1 ? d with { Parameter = spline.Foot(d.Point, d.Parameter).Parameter } : d).ToList();
            var ordered = true;
            for (var i = 1; i < moved.Count; i++)
                if (moved[i].Parameter < moved[i - 1].Parameter)
                {
                    ordered = false;
                    break;
                }
            if (ordered && Interlaced(degree, knots, moved))
                working = moved;
            else if (working.SequenceEqual(chords))
                break;
            else if (Interlaced(degree, knots, chords))
                working = chords.ToList();
            else
                throw new ToothFitException(ToothFitRefusal.FitNotSolvable);
            solved = Solve(degree, knots, working, first, last, directions);
        }
        return solved;
    }

    private static Solved Solve(int degree, double[] knots, IReadOnlyList<Datum> data, Point2d first, Point2d last,
        (Vector2d? Start, Vector2d? End) directions)
    {
        var count = knots.Length - degree - 1;
        var slots = new ControlSlot[count];
        var unknowns = 0;
        slots[0] = new(first, null, -1);
        slots[^1] = new(last, null, -1);
        for (var i = 1; i + 1 < count; i++)
        {
            if (i == 1 && directions.Start is { } start)
                slots[i] = new(first, start, unknowns++);
            else if (i + 2 == count && directions.End is { } end)
                slots[i] = new(last, -end, unknowns++);
            else
            {
                slots[i] = new(default, null, unknowns);
                unknowns += 2;
            }
        }

        var matrix = new OrderedBandMatrix(unknowns, 2 * degree + 1);
        var right = new double[unknowns];
        Span<double> basis = stackalloc double[degree + 1];
        Span<(int Index, double Weight)> row = stackalloc (int, double)[degree + 1];
        foreach (var datum in data)
        {
            var start = SplineBasis.Evaluate(knots, datum.Parameter, basis, [], SplineKnotSide.Left);
            for (var axis = 0; axis < 2; axis++)
            {
                var known = 0d;
                var entries = 0;
                for (var i = 0; i <= degree; i++)
                {
                    var slot = slots[start + i];
                    var weight = basis[i];
                    known += weight * Component(slot.Origin, axis);
                    if (slot.Unknown < 0)
                        continue;
                    row[entries++] = slot.Direction is { } direction
                        ? (slot.Unknown, weight * direction[axis]) : (slot.Unknown + axis, weight);
                }
                var target = Component(datum.Point, axis) - known;
                for (var i = 0; i < entries; i++)
                {
                    var (a, weight) = row[i];
                    var share = datum.Weight * weight;
                    right[a] += share * target;
                    for (var j = i; j < entries; j++)
                        matrix.AddUpper(a, row[j].Index, share * row[j].Weight);
                }
            }
        }

        if (matrix.FactorWithRelativePivot(1e-14) is not { } factor || !factor.Substitute(right))
            throw new ToothFitException(ToothFitRefusal.FitNotSolvable);
        var controls = new Point2d[count];
        controls[0] = first;
        controls[^1] = last;
        var (firstDistance, lastDistance) = (double.PositiveInfinity, double.PositiveInfinity);
        for (var i = 1; i + 1 < count; i++)
        {
            var slot = slots[i];
            var value = right[slot.Unknown];
            if (slot.Direction is { } direction)
            {
                controls[i] = slot.Origin.Along(direction, value);
                if (i == 1)
                    firstDistance = value;
                else
                    lastDistance = value;
            }
            else
                controls[i] = new(value, right[slot.Unknown + 1]);
            if (!controls[i].IsFinite)
                throw new ToothFitException(ToothFitRefusal.NonfiniteFit);
        }
        return new(controls, firstDistance, lastDistance);
    }

    private static bool Interlaced(int degree, double[] knots, IReadOnlyList<Datum> data)
    {
        var count = knots.Length - degree - 1;
        var next = 0;
        var used = double.NegativeInfinity;
        Span<double> basis = stackalloc double[degree + 1];
        for (var j = 1; j + 1 < count; j++)
        {
            var found = false;
            while (next < data.Count)
            {
                var d = data[next++];
                if (!(d.Weight > 0 && d.Parameter > used))
                    continue;
                var first = SplineBasis.Evaluate(knots, d.Parameter, basis, [], SplineKnotSide.Left);
                if (first > j)
                    return false;
                if (j <= first + degree && basis[j - first] > 0)
                {
                    used = d.Parameter;
                    found = true;
                    break;
                }
            }
            if (!found)
                return false;
        }
        return true;
    }

    private static (Datum[] Data, double[] Parameters) GetData(Point2d[] points)
    {
        if (points.Length is < 2 or > MaximumCurvePoints)
            throw new ToothFitException(ToothFitRefusal.CurvePointCount);
        var parameters = new double[points.Length];
        for (var i = 1; i < points.Length; i++)
            parameters[i] = parameters[i - 1] + Distance(points[i - 1], points[i]);
        var total = parameters[^1];
        if (!(total > 0 && double.IsFinite(total)))
            throw new ToothFitException(ToothFitRefusal.CurveHasNoLength);
        for (var i = 1; i + 1 < parameters.Length; i++)
            parameters[i] /= total;
        parameters[^1] = 1;
        var data = new Datum[points.Length];
        for (var i = 0; i < data.Length; i++)
        {
            var before = i == 0 ? 0 : parameters[i] - parameters[i - 1];
            var after = i + 1 == data.Length ? 0 : parameters[i + 1] - parameters[i];
            data[i] = new(parameters[i], points[i], .5 * (before + after), parameters[i]);
        }
        return (data, parameters);
    }

    private static Datum[] Thin(Datum[] all)
    {
        var step = (all.Length + MaximumWorkingPoints - 1) / MaximumWorkingPoints;
        if (step <= 1)
            return all;
        var result = new List<Datum>();
        for (var i = 0; i < all.Length; i += step)
            result.Add(all[i] with { Weight = all[i].Weight * step });
        if (result[^1].Parameter != all[^1].Parameter)
            result.Add(all[^1]);
        return [.. result];
    }

    private static List<Datum> Fill(List<Datum> working, Datum[] source, int degree, double[] knots, int need)
    {
        var held = new int[knots.Length - degree - 1];
        foreach (var d in working)
            held[SpanOf(degree, knots, d.Parameter)]++;
        var added = new List<Datum>();
        for (var i = degree; i < held.Length; i++)
        {
            var (a, b) = (knots[i], knots[i + 1]);
            if (!(b > a) || held[i] >= need)
                continue;
            var ca = BetweenPaces(working, a, false);
            var cb = BetweenPaces(working, b, false);
            for (var j = 1; j <= need; j++)
            {
                var chord = ca + (cb - ca) * j / (need + 1);
                var u = BetweenPaces(working, chord, true);
                if (u > a && u < b)
                    added.Add(new(u, OnChords(source, chord), 0, chord));
            }
        }
        if (added.Count == 0)
            return working;
        var merged = working.Concat(added).OrderBy(d => d.Parameter).ThenBy(d => d.Chord).ToList();
        for (var i = 0; i < merged.Count; i++)
        {
            var before = merged[Math.Max(0, i - 1)].Chord;
            var after = merged[Math.Min(i + 1, merged.Count - 1)].Chord;
            merged[i] = merged[i] with { Weight = .5 * Math.Max(0, after - before) };
        }
        return merged;
    }

    private static double BetweenPaces(IReadOnlyList<Datum> data, double u, bool fromChord)
    {
        var index = LowerBound(data, u, fromChord);
        var a = data[Math.Max(0, index - 1)];
        var b = data[Math.Min(index, data.Count - 1)];
        var (s, t) = fromChord ? (a.Chord, b.Chord) : (a.Parameter, b.Parameter);
        var (from, to) = fromChord ? (a.Parameter, b.Parameter) : (a.Chord, b.Chord);
        return t > s ? from + (u - s) / (t - s) * (to - from) : to;
    }

    private static Point2d OnChords(IReadOnlyList<Datum> data, double chord)
    {
        var index = LowerBound(data, chord, true);
        var a = data[Math.Max(0, index - 1)];
        var b = data[Math.Min(index, data.Count - 1)];
        return b.Chord > a.Chord ? a.Point.Along(b.Point.OffsetFrom(a.Point), (chord - a.Chord) / (b.Chord - a.Chord)) : b.Point;
    }

    private static int LowerBound(IReadOnlyList<Datum> data, double parameter, bool byChord)
    {
        var low = 0;
        var high = data.Count;
        while (low < high)
        {
            var mid = (low + high) / 2;
            if ((byChord ? data[mid].Chord : data[mid].Parameter) < parameter)
                low = mid + 1;
            else
                high = mid;
        }
        return low;
    }

    private static double[] Carry(double[] parameters, double[] chords, double[] moved)
    {
        var result = new double[parameters.Length];
        var j = 0;
        for (var i = 0; i < result.Length; i++)
        {
            var u = parameters[i];
            while (j + 2 < chords.Length && chords[j + 1] <= u)
                j++;
            var (first, second) = (chords[j], chords[j + 1]);
            result[i] = second > first ? Math.Clamp(moved[j] + (u - first) / (second - first) * (moved[j + 1] - moved[j]), 0, 1) : u;
        }
        return result;
    }

    private static double[] InitialKnots(int degree, int inner)
    {
        var result = new double[2 * (degree + 1) + inner];
        for (var i = 1; i <= inner; i++)
            result[degree + i] = i / (double)(inner + 1);
        result.AsSpan(degree + 1 + inner).Fill(1);
        return result;
    }

    private static Point2d[] Clean(ReadOnlySpan<Point2d> points)
    {
        var clean = new List<Point2d>(points.Length);
        foreach (var p in points)
            if (clean.Count == 0 || p != clean[^1])
                clean.Add(p);
        return [.. clean];
    }

    private static int SpanOf(int degree, double[] knots, double u) => SplineBasis.FindSpan(knots, degree, u, SplineKnotSide.Left);

    private static double Component(Point2d point, int axis) => axis == 0 ? point.X : point.Y;
}
