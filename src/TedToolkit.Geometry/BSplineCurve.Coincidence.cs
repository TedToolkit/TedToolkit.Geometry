// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the endpoint pairing and interval verification in SmCurve::GlobalCoincidenceChecker.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    internal SplineCurveOverlap[] FindCoincidentSpans(BSplineCurve other, ParameterInterval interval, ParameterInterval otherInterval,
        double tolerance = 0)
    {
        var contact = IntersectTrees(other, tolerance, CreateIntersectionTree(interval), other.CreateIntersectionTree(otherInterval),
            overlapsOnly: true);
        return [.. contact.LinearOverlaps, .. contact.CurvedOverlaps];
    }

    internal bool FitsAlignedCurve(BSplineCurve other, double tolerance)
    {
        var interval = new ParameterInterval(DomainStart, DomainEnd);
        var aligned = other.DomainStart == DomainStart && other.DomainEnd == DomainEnd ? other : other.Reparameterize(interval);
        var breaks = Knots.ToArray().Concat(aligned.Knots.ToArray()).Where(t => DomainStart < t && t < DomainEnd)
            .Distinct().Order();
        var start = DomainStart;
        foreach (var end in breaks.Append(DomainEnd))
        {
            var span = new ParameterInterval(start, end);
            if (!HaveMatchingBezierParameterizations(Extract(span), aligned.Extract(span), tolerance))
                return false;
            start = end;
        }
        return true;
    }

    private readonly record struct SpanOverlap(double FirstStart, double FirstEnd, double SecondStart, double SecondEnd, double Distance)
    {
        public ParameterInterval First => new(FirstStart, FirstEnd);
        public ParameterInterval Second => new(SecondStart, SecondEnd);
        public SplineCurveOverlap ToSource(IntersectionSpan first, IntersectionSpan second)
        {
            var u0 = first.Domain.Evaluate(FirstStart);
            var u1 = first.Domain.Evaluate(FirstEnd);
            var v0 = second.Domain.Evaluate(SecondStart);
            var v1 = second.Domain.Evaluate(SecondEnd);
            if (u0 == u1 || v0 == v1)
                throw new ArithmeticException("Coincidence endpoints cannot be separated on the source parameter grid.");
            return new(new(u0, u1), v0, v1, Distance);
        }
    }

    private static bool TryMatchBezierControls(BSplineCurve first, BSplineCurve second, double limit, out SpanOverlap match)
    {
        match = default;
        if (first.Degree != second.Degree)
            return false;
        for (var reversed = 0; reversed <= 1; reversed++)
        {
            var gap = 0d;
            var sameWeights = true;
            var scaleA = MaximumControlMagnitude(first.Weights);
            var scaleB = MaximumControlMagnitude(second.Weights);
            for (var i = 0; i <= first.Degree; i++)
            {
                var j = reversed == 0 ? i : first.Degree - i;
                var a = first.Weights.IsEmpty ? 1 : first.Weights[i] / scaleA;
                var b = second.Weights.IsEmpty ? 1 : second.Weights[j] / scaleB;
                if (!(a > 0) || a != b)
                {
                    sameWeights = false;
                    break;
                }
                gap = Math.Max(gap, first.ControlPoints[i].OffsetFrom(second.ControlPoints[j]).Length);
            }
            if (sameWeights && gap <= limit)
            {
                // With the same rational basis the difference is a convex combination of these offsets.
                match = new(0, 1, reversed, 1 - reversed, gap);
                return true;
            }
        }
        return false;
    }

    private static List<SpanOverlap> FindCurvedOverlaps(IntersectionHull a, IntersectionHull b,
        List<(double First, double Second)> anchors, double limit, double roundoff)
    {
        var pairs = anchors.Distinct().OrderBy(anchor => anchor.First).ThenBy(anchor => anchor.Second).ToArray();
        var possible = new List<SpanOverlap>();
        for (var i = 0; i < pairs.Length - 1; i++)
        {
            for (var j = i + 1; j < pairs.Length; j++)
            {
                var (u0, v0) = pairs[i];
                var (u1, v1) = pairs[j];
                const double resolution = 64 * PointQueryRoundoff;
                if (u1 - u0 > resolution && Math.Abs(v1 - v0) > resolution)
                    possible.Add(new(u0, u1, v0, v1, 0));
            }
        }

        var verified = new List<SpanOverlap>();
        foreach (var candidate in possible.OrderByDescending(range => range.First.Length * range.Second.Length))
        {
            if (verified.Any(previous => InteriorOverlaps(previous.First, candidate.First) && InteriorOverlaps(previous.Second, candidate.Second)))
                continue;
            var first = a.Curve.Extract(candidate.First).Reparameterize(new(0, 1));
            var second = b.Curve.Extract(candidate.Second).Reparameterize(new(0, 1));
            if (candidate.SecondStart > candidate.SecondEnd)
                second = second.Reverse();
            if (VerifyCurveCoincidence(first, second, limit, roundoff, out var gap))
                verified.Add(candidate with { Distance = gap });
        }
        return verified;

        static bool InteriorOverlaps(ParameterInterval x, ParameterInterval y) => Math.Max(x.Min, y.Min) < Math.Min(x.Max, y.Max);
    }

    private static bool VerifyCurveCoincidence(BSplineCurve first, BSplineCurve second, double limit, double roundoff, out double gap)
    {
        var start = first.ControlPoints[0].OffsetFrom(second.ControlPoints[0]).Length;
        var end = first.ControlPoints[^1].OffsetFrom(second.ControlPoints[^1]).Length;
        gap = Math.Max(start, end);
        if (gap > limit)
            return false;

        var degree = Math.Max(first.Degree, second.Degree);
        var sampleCount = Math.Max(16, checked(4 * degree + 4));
        var firstHull = new IntersectionHull(first);
        var secondHull = new IntersectionHull(second);
        // A pair of endpoints from a tiny neighborhood of one isolated contact is not evidence of a range.
        // A representation-level match is handled separately, including very short genuine overlaps.
        if (Math.Min(firstHull.Bounds.MaximumLength, secondHull.Bounds.MaximumLength) <= roundoff)
            return false;
        if (TryMatchBezierControls(first, second, limit, out var match) && match.SecondStart == 0)
        {
            gap = match.Distance;
            return true;
        }

        if (HaveMatchingBezierParameterizations(first, second, limit))
        {
            for (var i = 1; i < sampleCount; i++)
            {
                var t = i / (double)sampleCount;
                gap = Math.Max(gap, first.Evaluate(t).OffsetFrom(second.Evaluate(t)).Length);
            }
            return gap <= limit;
        }

        // Compare the traces in physical order even when their parameter speeds differ.
        if (firstHull.Chord.TryNormalizeDirection(out var axis) &&
            TryMonotoneProjection(first, axis, out var widthA) && TryMonotoneProjection(second, axis, out var widthB))
        {
            var maximum = gap;
            for (var i = 1; i < sampleCount; i++)
            {
                var fraction = i / (double)sampleCount;
                var p = EvaluateProjectedFraction(first, axis, widthA * fraction);
                var q = EvaluateProjectedFraction(second, axis, widthB * fraction);
                maximum = Math.Max(maximum, p.OffsetFrom(q).Length);
                if (maximum > limit)
                    break;
            }
            if (maximum <= limit)
            {
                gap = maximum;
                return true;
            }
        }

        return VerifyOrderedDrops(first, second, sampleCount, limit, ref gap) &&
            VerifyOrderedDrops(second, first, sampleCount, limit, ref gap);
    }

    private static bool HaveMatchingBezierParameterizations(BSplineCurve first, BSplineCurve second, double limit)
    {
        var degree = Math.Max(first.Degree, second.Degree);
        var a = first.ElevateDegree(degree);
        var b = second.ElevateDegree(degree);
        ReadOnlySpan<double> weightsA = a.Weights;
        ReadOnlySpan<double> weightsB = b.Weights;
        if (weightsA.IsEmpty != weightsB.IsEmpty)
        {
            var unitWeights = new double[degree + 1];
            Array.Fill(unitWeights, 1);
            if (weightsA.IsEmpty)
                weightsA = unitWeights;
            else
                weightsB = unitWeights;
        }
        return FitsBezierDifference(a.ControlPoints, b.ControlPoints, weightsA, weightsB, limit);
    }

    private static bool TryMonotoneProjection(BSplineCurve curve, Vector3d axis, out double width)
    {
        var controls = curve.ControlPoints;
        width = controls[^1].OffsetFrom(controls[0]).Dot(axis);
        if (!(width > 0))
            return false;
        for (var i = 1; i < controls.Length; i++)
            if (controls[i].OffsetFrom(controls[i - 1]).Dot(axis) < 0)
                return false;
        return true;
    }

    private static Point3d EvaluateProjectedFraction(BSplineCurve curve, Vector3d axis, double target) =>
        curve.Evaluate(FindMonotoneProjectionParameter(curve, axis, target));

    private static double FindMonotoneProjectionParameter(BSplineCurve curve, Vector3d axis, double target)
    {
        var origin = curve.ControlPoints[0];
        if (target <= 0)
            return 0;
        if (target >= curve.ControlPoints[^1].OffsetFrom(origin).Dot(axis))
            return 1;
        var lo = 0d;
        var hi = 1d;
        while (true)
        {
            var mid = (lo + hi) * .5;
            var point = curve.Evaluate(mid);
            var projected = point.OffsetFrom(origin).Dot(axis);
            if (projected == target || !(lo < mid && mid < hi))
                return mid;
            if (projected < target)
                lo = mid;
            else
                hi = mid;
        }
    }

    private static bool VerifyOrderedDrops(BSplineCurve source, BSplineCurve target, int count, double limit, ref double gap)
    {
        var previous = 0d;
        for (var i = 1; i < count; i++)
        {
            var parameter = i / (double)count;
            var point = source.Evaluate(parameter);
            var options = new CurvePointSearchOptions(CurvePointQuery.Closest, SingleResult: true);
            var solution = target.SolvePointInSpans(point, options, new(0, 1))[0];
            if (solution.IsRange || solution.Distance > limit || !(previous < solution.Parameters.Min && solution.Parameters.Min < 1))
                return false;
            var first = source.EvaluateWithDerivative(parameter).Derivative;
            var second = target.EvaluateWithDerivative(solution.Parameters.Min).Derivative;
            if (!first.TryNormalizeDirection(out var a) || !second.TryNormalizeDirection(out var b) || a.Dot(b) <= .5)
                return false;
            gap = Math.Max(gap, solution.Distance);
            previous = solution.Parameters.Min;
        }
        return true;
    }

    private static void AddUncoveredCells(IntersectionHull a, IntersectionHull b, List<SpanOverlap> ranges,
        Stack<(IntersectionHull First, IntersectionHull Second)> pending)
    {
        if (ranges.Count == 0)
        {
            pending.Push((a, b));
            return;
        }
        var first = Divide(a, ranges.SelectMany(range => new[] { range.FirstStart, range.FirstEnd }));
        var second = Divide(b, ranges.SelectMany(range => new[] { range.SecondStart, range.SecondEnd }));
        foreach (var x in first)
        foreach (var y in second)
            if (!ranges.Any(range => Covers(range.First, x.Domain) && Covers(range.Second, y.Domain)))
                pending.Push((x, y));

        static bool Covers(ParameterInterval outer, ParameterInterval inner) => outer.Min <= inner.Min && inner.Max <= outer.Max;

        static IntersectionHull[] Divide(IntersectionHull hull, IEnumerable<double> cuts)
        {
            var boundaries = cuts.Append(0).Append(1).Distinct().Order().ToArray();
            var pieces = new IntersectionHull[boundaries.Length - 1];
            for (var i = 0; i < pieces.Length; i++)
                pieces[i] = new(hull.Curve.Extract(new(boundaries[i], boundaries[i + 1])));
            return pieces;
        }
    }

    internal static SplineCurveOverlap[] JoinContinuousOverlaps(IEnumerable<SplineCurveOverlap> overlaps, BSplineCurve first, BSplineCurve second)
    {
        var joined = new List<SplineCurveOverlap>();
        foreach (var range in overlaps.OrderBy(item => item.FirstParameters.Min).ThenBy(item => item.SecondStartParameter))
        {
            var reversed = range.SecondStartParameter > range.SecondEndParameter;
            var index = joined.FindIndex(previous =>
                (previous.SecondStartParameter > previous.SecondEndParameter) == reversed &&
                AreOverlapEndpointsAdjacent(first, previous.FirstParameters.Max, range.FirstParameters.Min, reversed: false) &&
                AreOverlapEndpointsAdjacent(second, previous.SecondEndParameter, range.SecondStartParameter, reversed));
            if (index < 0)
                joined.Add(range);
            else
            {
                var previous = joined[index];
                joined[index] = new(new(previous.FirstParameters.Min, range.FirstParameters.Max), previous.SecondStartParameter,
                    range.SecondEndParameter, Math.Max(previous.Distance, range.Distance));
            }
        }
        return joined.ToArray();
    }

    private static bool AreOverlapEndpointsAdjacent(BSplineCurve curve, double from, double to, bool reversed)
    {
        var scale = Math.Max(Math.Abs(from), Math.Abs(to));
        var parameterFloor = 128 * PointQueryRoundoff * Math.Max(scale, curve.DomainEnd - curve.DomainStart);
        if (Math.Abs(from - to) > parameterFloor)
            return false;
        var a = curve.Evaluate(from, reversed ? SplineKnotSide.Right : SplineKnotSide.Left);
        var b = curve.Evaluate(to, reversed ? SplineKnotSide.Left : SplineKnotSide.Right);
        return a.OffsetFrom(b).Length <= 128 * PointQueryRoundoff * Math.Max(a.MaximumMagnitude, b.MaximumMagnitude);
    }
}
