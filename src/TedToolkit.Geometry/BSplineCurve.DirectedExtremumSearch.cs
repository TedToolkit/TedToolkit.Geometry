// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the directed alignment and tangent equations in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private enum DirectedPairObjective { Minimum, Maximum, SignedMinimum }

    private readonly record struct DirectedExtremumOptions(double DistanceTolerance, double? DistanceLimit, bool SingleResult,
        DirectedPairObjective Objective = DirectedPairObjective.Minimum);

    private sealed class DirectedExtremumSearch(BSplineCurve first, BSplineCurve second, PointQueryMetric metric,
        ProjectionCoordinates axes, DirectedExtremumOptions options)
    {
        private const double Roundoff = 96 * PointQueryRoundoff;
        private const int MaximumDepth = 22;
        private readonly List<(double Rank, CurvePairDistanceSolution Solution)> _candidates = [];
        private double _best;
        private double _tolerance;
        private double _limit;
        private double _firstResolution;
        private double _secondResolution;
        private int _remaining = 200_000;

        private double AcceptanceBound => Math.Min(_limit, _best + _tolerance) + Roundoff;

        private double Rank(double gap) => options.Objective switch
        {
            DirectedPairObjective.Maximum => -Math.Abs(gap),
            DirectedPairObjective.SignedMinimum => gap,
            _ => Math.Abs(gap),
        };

        public CurvePairDistanceSolution[] Run(ParameterInterval firstDomain, ParameterInterval secondDomain)
        {
            var (a, b, scale) = ProjectCurvePair(first, second, first.Evaluate(firstDomain.Min), metric, axes);
            _tolerance = Math.Min(8, options.DistanceTolerance / scale);
            _best = options.Objective == DirectedPairObjective.Maximum ? 0 : 8;
            _limit = options.DistanceLimit is { } limit
                ? options.Objective == DirectedPairObjective.Maximum ? -Math.Max(0, limit - options.DistanceTolerance) / scale
                    : (limit + options.DistanceTolerance) / scale
                : double.PositiveInfinity;
            _firstResolution = 512 * PointQueryRoundoff * firstDomain.Length;
            _secondResolution = 512 * PointQueryRoundoff * secondDomain.Length;
            var left = CreateBranches(a, firstDomain);
            var right = CreateBranches(b, secondDomain);
            foreach (var x in left)
                foreach (var y in right)
                    SearchPair(x, y);

            var ordered = _candidates.Where(candidate => candidate.Rank <= AcceptanceBound)
                .Select(candidate => candidate.Solution).OrderBy(solution => Rank(solution.SignedDistance))
                .ThenBy(solution => solution.Start.FirstParameter).ThenBy(solution => solution.Start.SecondParameter).ToArray();
            var distinct = ordered.Where(solution => solution.IsRange || !ordered.Any(range => range.IsRange &&
                Covers(range, solution.Start))).ToArray();
            return options.SingleResult && distinct.Length > 1 ? [distinct[0]] : distinct;
        }

        private static List<Branch> CreateBranches(BSplineCurve curve, ParameterInterval domain)
        {
            var result = new List<Branch>();
            foreach (var span in GetProjectedPairSpans(curve, domain))
            {
                var hull = span.Hull;
                if (span.IsPoint)
                {
                    result.Add(new(span, hull, new(0)));
                    continue;
                }
                var coordinate = hull.Bounds.Size.X > Roundoff ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
                var previous = 0d;
                foreach (var end in CoordinateStationaryParameters(hull.Curve, coordinate))
                {
                    if (end <= previous || span.Domain.Evaluate(end) == span.Domain.Evaluate(previous))
                        continue;
                    var range = new ParameterInterval(previous, end);
                    var branch = new Branch(span, Restrict(hull, range.Min, range.Max), range);
                    if (result.Count > 0)
                    {
                        branch.Previous = result[^1];
                        result[^1].Next = branch;
                    }
                    result.Add(branch);
                    previous = end;
                }
            }
            return result;
        }

        private void SearchPair(Branch a, Branch b)
        {
            if (!TryShareTransverse(a, b, out var shared))
                return;
            if (a.FixedTransverse || b.FixedTransverse)
            {
                SearchLongitudinal(a, b, shared.Min);
                return;
            }
            var left = ReadSample(a, b, shared.Min);
            if (shared.Length == 0)
            {
                AddPoint(a, b, left);
                return;
            }
            var right = ReadSample(a, b, shared.Max);
            var hullA = Restrict(a.Hull, left.U, right.U);
            var hullB = Restrict(b.Hull, left.V, right.V);
            if (Math.Abs(left.Gap - right.Gap) <= Roundoff &&
                (hullA.IsLinear && hullB.IsLinear || IsConstantGap(hullA, hullB, left.Gap, left.U > right.U, left.V > right.V)))
            {
                Add(a, b, left, right, independent: false);
                return;
            }
            AddPoint(a, b, left);
            AddPoint(a, b, right);

            var pending = new Stack<(Sample Left, Sample Right, int Depth)>();
            pending.Push((left, right, 0));
            while (pending.TryPop(out var cell))
            {
                if (--_remaining < 0)
                    throw new ArithmeticException("The directed curve-pair search exceeded the subdivision budget.");
                var (lo, hi, depth) = cell;
                var x = Restrict(a.Hull, lo.U, hi.U);
                var y = Restrict(b.Hull, lo.V, hi.V);
                var low = y.Bounds.Min.Y - x.Bounds.Max.Y;
                var high = y.Bounds.Max.Y - x.Bounds.Min.Y;
                var optimistic = options.Objective switch
                {
                    DirectedPairObjective.Maximum => -Math.Max(Math.Abs(low), Math.Abs(high)),
                    DirectedPairObjective.SignedMinimum => low,
                    _ => Math.Max(0, Math.Max(low, -high)),
                };
                if (optimistic > AcceptanceBound)
                    continue;
                if ((x.IsLinear && y.IsLinear) || HaveTransverseCones(x, y))
                {
                    // A stationary extremum can lie precisely on a subdivision edge.
                    CheckTerminal(a, b, lo, hi);
                    continue;
                }
                var mid = lo.X + (hi.X - lo.X) * .5;
                if (!(lo.X < mid && mid < hi.X))
                {
                    CheckTerminal(a, b, lo, hi);
                    continue;
                }
                var middle = ReadSample(a, b, mid);
                if (depth >= MaximumDepth)
                {
                    CheckTerminal(a, b, lo, middle);
                    CheckTerminal(a, b, middle, hi);
                    continue;
                }
                pending.Push((middle, hi, depth + 1));
                pending.Push((lo, middle, depth + 1));
            }
        }

        private void SearchLongitudinal(Branch a, Branch b, double x)
        {
            var t = a.FixedTransverse ? a.Parameters : new(a.Invert(x, transverse: true));
            var s = b.FixedTransverse ? b.Parameters : new(b.Invert(x, transverse: true));
            var yA = a.FixedTransverse ? a.Longitudinal : new(a.Evaluate(t.Min).Y);
            var yB = b.FixedTransverse ? b.Longitudinal : new(b.Evaluate(s.Min).Y);
            if (options.Objective == DirectedPairObjective.Maximum)
            {
                ConsiderEndpoints(yA.Min, yB.Max);
                ConsiderEndpoints(yA.Max, yB.Min);
                return;
            }
            if (options.Objective == DirectedPairObjective.SignedMinimum)
            {
                ConsiderEndpoints(yA.Max, yB.Min);
                return;
            }
            if (yA.TryIntersect(yB, out var common))
            {
                var (u, uEnd) = Along(a, t, yA, common.Min, common.Max);
                var (v, vEnd) = Along(b, s, yB, common.Min, common.Max);
                Add(a, b, new(x, u, v, 0), new(x, uEnd, vEnd, 0),
                    independent: yA.Length == 0 && yB.Length == 0 && t.Length > 0 && s.Length > 0);
                return;
            }
            var aBelow = yA.Max < yB.Min;
            ConsiderEndpoints(aBelow ? yA.Max : yA.Min, aBelow ? yB.Min : yB.Max);

            void ConsiderEndpoints(double ya, double yb)
            {
                var (startA, endA) = Along(a, t, yA, ya, ya);
                var (startB, endB) = Along(b, s, yB, yb, yb);
                var sample = new Sample(x, startA, startB, yb - ya);
                if (startA == endA && startB == endB)
                    AddPoint(a, b, sample);
                else if (options.Objective == DirectedPairObjective.Minimum || IsLocalExtremum(a, b, sample))
                    Add(a, b, sample, new(x, endA, endB, yb - ya), independent: startA != endA && startB != endB);
            }

            static (double Start, double End) Along(Branch branch, ParameterInterval parameters, ParameterInterval y, double lo, double hi) =>
                y.Length == 0 ? (parameters.Min, parameters.Max) :
                    (branch.Invert(lo, transverse: false), branch.Invert(hi, transverse: false));
        }

        private void CheckZero(Branch a, Branch b, Sample left, Sample right)
        {
            if (left.Gap == 0 || right.Gap == 0 || Math.Sign(left.Gap) != Math.Sign(right.Gap))
                AddPoint(a, b, FindRoot(a, b, left, right, stationary: false));
        }

        private void CheckTerminal(Branch a, Branch b, Sample left, Sample right)
        {
            if (options.Objective == DirectedPairObjective.Minimum)
                CheckZero(a, b, left, right);
            var before = Slope(a, b, left);
            var after = Slope(a, b, right);
            if (before == 0 || after == 0 || Math.Sign(before) != Math.Sign(after))
                AddPoint(a, b, FindRoot(a, b, left, right, stationary: true));
        }

        private static Sample FindRoot(Branch a, Branch b, Sample left, Sample right, bool stationary)
        {
            var before = Value(left);
            var after = Value(right);
            while (before != 0 && after != 0)
            {
                var middle = left.X + (right.X - left.X) * .5;
                if (!(left.X < middle && middle < right.X))
                    break;
                var sample = ReadSample(a, b, middle);
                var value = Value(sample);
                if (value == 0)
                    return sample;
                if (Math.Sign(value) == Math.Sign(before))
                    (left, before) = (sample, value);
                else
                    (right, after) = (sample, value);
            }
            return Math.Abs(before) <= Math.Abs(after) ? left : right;

            double Value(Sample sample) => stationary ? Slope(a, b, sample) : sample.Gap;
        }

        private static double Slope(Branch a, Branch b, Sample sample)
        {
            var p = a.Velocity(sample.U);
            var q = b.Velocity(sample.V);
            return (p.X * q.Y - p.Y * q.X) * (a.IncreasesTransverse == b.IncreasesTransverse ? 1 : -1);
        }

        private static bool IsConstantGap(IntersectionHull a, IntersectionHull b, double gap, bool reverseA, bool reverseB)
        {
            var first = a.Curve.Reparameterize(new(0, 1));
            var second = b.Curve.Reparameterize(new(0, 1));
            if (reverseA)
                first = first.Reverse();
            if (reverseB)
                second = second.Reverse();
            var controls = new Point3d[second.ControlPoints.Length];
            for (var i = 0; i < controls.Length; i++)
            {
                var point = second.ControlPoints[i];
                controls[i] = new(point.X, point.Y - gap, point.Z);
            }
            var shifted = FromControlNet(second.Degree, controls, second.Knots, second.Weights);
            return VerifyCurveCoincidence(first, shifted, Roundoff, Roundoff, out _);
        }

        private static IntersectionHull Restrict(IntersectionHull hull, double t, double s)
        {
            var interval = new ParameterInterval(t, s);
            return interval == hull.Domain || interval.Length == 0 ? hull : new(hull.Curve.Extract(interval));
        }

        private static bool TryShareTransverse(Branch a, Branch b, out ParameterInterval shared)
        {
            if (a.Transverse.TryIntersect(b.Transverse, out shared))
                return true;
            var lower = Math.Max(a.Transverse.Min, b.Transverse.Min);
            var upper = Math.Min(a.Transverse.Max, b.Transverse.Max);
            if (lower - upper > Roundoff)
                return false;
            shared = new(upper + (lower - upper) * .5);
            return true;
        }

        private static Sample ReadSample(Branch a, Branch b, double x)
        {
            var u = a.Invert(x, transverse: true);
            var v = b.Invert(x, transverse: true);
            return new(x, u, v, b.Evaluate(v).Y - a.Evaluate(u).Y);
        }

        private void AddPoint(Branch a, Branch b, Sample candidate)
        {
            if (Rank(candidate.Gap) <= AcceptanceBound && IsLocalExtremum(a, b, candidate))
                Add(a, b, candidate, candidate, independent: false);
        }

        private bool IsLocalExtremum(Branch a, Branch b, Sample candidate)
        {
            var gap = Math.Abs(candidate.Gap);
            if (options.Objective == DirectedPairObjective.Minimum && gap <= Roundoff)
                return true;
            foreach (var left in a.ContinuousBranches(candidate.U))
                foreach (var right in b.ContinuousBranches(candidate.V))
                {
                    if (!TryShareTransverse(left, right, out var shared) || !shared.Contains(candidate.X, Roundoff))
                        continue;
                    if (left.FixedTransverse || right.FixedTransverse)
                    {
                        var y = left.FixedTransverse ? left.Longitudinal : new(left.Evaluate(left.Invert(candidate.X, true)).Y);
                        var z = right.FixedTransverse ? right.Longitudinal : new(right.Evaluate(right.Invert(candidate.X, true)).Y);
                        if (HasBetterLongitudinalNeighbor(candidate.Gap, z.Min - y.Max, z.Max - y.Min))
                            return false;
                        continue;
                    }
                    var signedSlope = Slope(left, right, ReadSample(left, right, candidate.X));
                    var rankSlope = options.Objective switch
                    {
                        DirectedPairObjective.Maximum => -Math.Sign(candidate.Gap) * signedSlope,
                        DirectedPairObjective.SignedMinimum => signedSlope,
                        _ => Math.Sign(candidate.Gap) * signedSlope,
                    };
                    if ((candidate.X > shared.Min && rankSlope > Roundoff) ||
                        (candidate.X < shared.Max && rankSlope < -Roundoff))
                        return false;
                    var step = shared.Length * 1e-5;
                    var before = Math.Max(shared.Min, candidate.X - step);
                    var after = Math.Min(shared.Max, candidate.X + step);
                    var threshold = Rank(candidate.Gap) - Roundoff;
                    if ((before < candidate.X && Rank(ReadSample(left, right, before).Gap) < threshold) ||
                        (after > candidate.X && Rank(ReadSample(left, right, after).Gap) < threshold))
                        return false;
                }
            return true;
        }

        private bool HasBetterLongitudinalNeighbor(double gap, double low, double high)
        {
            if (options.Objective == DirectedPairObjective.SignedMinimum)
                return low < gap - Roundoff;
            if (options.Objective == DirectedPairObjective.Minimum)
                return Math.Max(0, Math.Max(low, -high)) < Math.Abs(gap) - Roundoff;
            // Only the side of the current signed gap can increase the distance locally.
            return (gap >= -Roundoff && high > Math.Abs(gap) + Roundoff) ||
                   (gap <= Roundoff && low < -Math.Abs(gap) - Roundoff);
        }

        private void Add(Branch a, Branch b, Sample firstSample, Sample lastSample, bool independent)
        {
            var rank = Rank(firstSample.Gap);
            if (rank > AcceptanceBound)
                return;
            var start = ReadCurvePairWitness(first, second, a.Span, b.Span, firstSample.U, firstSample.V);
            var end = firstSample == lastSample ? start : ReadCurvePairWitness(first, second, a.Span, b.Span, lastSample.U, lastSample.V);
            if (start.FirstParameter > end.FirstParameter ||
                start.FirstParameter == end.FirstParameter && start.SecondParameter > end.SecondParameter)
                (start, end) = (end, start);
            var distance = metric.Between(start.SecondPoint, start.FirstPoint).Dot(axes.Y);
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The directed distance exceeds the finite range.");
            var solution = new CurvePairDistanceSolution(start, end, distance, independent);
            _best = Math.Min(_best, rank);
            for (var i = 0; i < _candidates.Count; i++)
            {
                var existing = _candidates[i];
                if (!SameWitness(existing.Solution.Start, start) || !SameWitness(existing.Solution.End, end))
                    continue;
                if (rank < existing.Rank)
                    _candidates[i] = (rank, solution);
                return;
            }
            _candidates.Add((rank, solution));
        }

        private bool Covers(CurvePairDistanceSolution range, CurvePairWitness witness) =>
            SameWitness(range.Start, witness) || SameWitness(range.End, witness) ||
            range.HasIndependentParameters &&
            new ParameterInterval(range.Start.FirstParameter, range.End.FirstParameter).Contains(witness.FirstParameter, _firstResolution) &&
            new ParameterInterval(range.Start.SecondParameter, range.End.SecondParameter).Contains(witness.SecondParameter, _secondResolution) &&
            !first.HasPointQueryBreak(witness.FirstParameter) && !second.HasPointQueryBreak(witness.SecondParameter);

        private bool SameWitness(CurvePairWitness a, CurvePairWitness b) =>
            Math.Abs(a.FirstParameter - b.FirstParameter) <= _firstResolution &&
            Math.Abs(a.SecondParameter - b.SecondParameter) <= _secondResolution &&
            (a.FirstSide == b.FirstSide || !first.HasPointQueryBreak(a.FirstParameter)) &&
            (a.SecondSide == b.SecondSide || !second.HasPointQueryBreak(a.SecondParameter));

        private readonly record struct Sample(double X, double U, double V, double Gap);

        private sealed class Branch(IntersectionSpan span, IntersectionHull hull, ParameterInterval parameters)
        {
            public IntersectionSpan Span { get; } = span;
            public IntersectionHull Hull { get; } = hull;
            public ParameterInterval Parameters { get; } = parameters;
            public bool FixedTransverse { get; } = hull.Bounds.Size.X <= Roundoff;
            public bool IncreasesTransverse { get; } = hull.Start.X <= hull.End.X;
            public ParameterInterval Transverse { get; } = hull.Bounds.Size.X <= Roundoff ? new(hull.Start.X) : new(hull.Start.X, hull.End.X);
            public ParameterInterval Longitudinal { get; } = hull.Bounds.Size.Y <= Roundoff ? new(hull.Start.Y) : new(hull.Start.Y, hull.End.Y);
            public Branch? Previous { get; set; }
            public Branch? Next { get; set; }

            public Point3d Evaluate(double t) => Hull.Curve.Evaluate(t, t == Parameters.Max ? SplineKnotSide.Left : SplineKnotSide.Right);

            public Vector3d Velocity(double t)
            {
                var (_, derivative) = Hull.Curve.EvaluateWithDerivative(t, t == Parameters.Max ? SplineKnotSide.Left : SplineKnotSide.Right);
                return derivative.TryNormalizeDirection(out var unit) ? unit : default;
            }

            public double Invert(double value, bool transverse)
            {
                var lo = Parameters.Min;
                var hi = Parameters.Max;
                var before = Coordinate(Hull.Start);
                var after = Coordinate(Hull.End);
                var increasing = before <= after;
                if (increasing ? value <= before : value >= before)
                    return lo;
                if (increasing ? value >= after : value <= after)
                    return hi;
                while (true)
                {
                    var mid = lo + (hi - lo) * .5;
                    if (!(lo < mid && mid < hi))
                        return Math.Abs(value - before) <= Math.Abs(value - after) ? lo : hi;
                    var current = Coordinate(Evaluate(mid));
                    if (current == value)
                        return mid;
                    if ((current < value) == increasing)
                        (lo, before) = (mid, current);
                    else
                        (hi, after) = (mid, current);
                }

                double Coordinate(Point3d point) => transverse ? point.X : point.Y;
            }

            public IEnumerable<Branch> ContinuousBranches(double t)
            {
                yield return this;
                if (t == Parameters.Min && Previous is { } before && Hull.Start.OffsetFrom(before.Hull.End).Length <= Roundoff &&
                    Span.Domain.Evaluate(t) == before.Span.Domain.Evaluate(before.Parameters.Max))
                    yield return before;
                if (t == Parameters.Max && Next is { } after && Hull.End.OffsetFrom(after.Hull.Start).Length <= Roundoff &&
                    Span.Domain.Evaluate(t) == after.Span.Domain.Evaluate(after.Parameters.Min))
                    yield return after;
            }
        }
    }
}
