// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_AT_DISTANCE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A pair or continuous family of pairs separated by a specified distance.</summary>
/// <param name="Start">The isolated pair or the first pair of a range.</param>
/// <param name="End">The final pair of a range. The second parameter can decrease.</param>
/// <param name="Distance">The measured distance at the first pair.</param>
/// <param name="HasIndependentParameters">Whether both parameters can vary independently over the range.</param>
public readonly record struct CurvePairDistanceMatch(CurvePairWitness Start, CurvePairWitness End, double Distance,
    bool HasIndependentParameters = false)
{
    /// <summary>Gets whether at least one solution parameter spans a range.</summary>
    public bool IsRange => Start.FirstParameter != End.FirstParameter || Start.SecondParameter != End.SecondParameter;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds pairs at the specified distance with a connector perpendicular to the second spline's tangent.</summary>
    /// <param name="other">The second spline, which supplies the tangent for the normality condition.</param>
    /// <param name="distance">A finite, nonnegative distance in model units.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <returns>Point pairs and ranges ordered by their first and second start parameters.</returns>
    /// <remarks>Swapping operands changes the normality condition. A constant second span has no tangent constraint.
    /// A point-sized interval on a nonconstant span uses its source tangent and retains distinct one-sided limits.
    /// The distance is evaluated within double-precision roundoff.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or the distance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairDistanceMatch[] FindPairsAtDistance(BSplineCurve other, double distance,
        ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
    {
        ArgumentNullException.ThrowIfNull(other);
        ArgumentOutOfRangeException.ThrowIfNegative(distance);
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        var firstDomain = ValidatePairInterval(this, interval, nameof(interval));
        var secondDomain = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        return new FixedCurvePairDistanceSearch(this, other, distance).Run(firstDomain, secondDomain);
    }

    private sealed partial class FixedCurvePairDistanceSearch(BSplineCurve first, BSplineCurve second, double distance)
    {
        private const double Roundoff = 64 * PointQueryRoundoff;
        private const double RootWidth = 1d / (1 << 22);
        private readonly List<CurvePairDistanceMatch> _matches = [];
        private double _target;
        private double _distanceFloor;
        private double _firstResolution;
        private double _secondResolution;
        private int _remaining = 250_000;

        public CurvePairDistanceMatch[] Run(ParameterInterval firstDomain, ParameterInterval secondDomain)
        {
            var (a, b, scale) = NormalizeCurvePair(first, second, first.Evaluate(firstDomain.Min), default, null);
            _target = distance / scale;
            // Normalized control coordinates lie in [-1, 1] in each component.
            if (_target > 4)
                return [];
            _distanceFloor = Roundoff * Math.Max(1, _target);
            _firstResolution = 512 * PointQueryRoundoff * firstDomain.Length;
            _secondResolution = 512 * PointQueryRoundoff * secondDomain.Length;
            new GlobalSolver<IntersectionSpan>().Traverse([CreateBoundedPairTree(a, firstDomain), CreateBoundedPairTree(b, secondDomain)],
                new(GlobalSearchMode.AtDistance, _distanceFloor, TargetDistance: _target), (branch, _) =>
                {
                    SearchPair(branch[0].Data!, branch[1].Data!);
                    return default;
                });
            return _matches.Where(candidate => candidate.IsRange || !_matches.Any(range => range.IsRange &&
                    (SamePair(range.Start, candidate.Start) || SamePair(range.End, candidate.Start))))
                .OrderBy(hit => hit.Start.FirstParameter).ThenBy(hit => hit.Start.SecondParameter).ToArray();
        }

        private void SearchPair(IntersectionSpan a, IntersectionSpan b)
        {
            if (a.IsPoint || a.IsConstantRange)
            {
                SearchFirstBoundary(a, b, 0);
                return;
            }
            if (b.IsPoint || b.IsConstantRange)
            {
                SearchSecondBoundary(a, b, 0);
                return;
            }
            if (b.Hull.IsLinear)
            {
                SearchLinearReceiver(a, b);
                return;
            }
            if (_target == 0 || CurvePairExtremumSearch.TryGetParallelPlaneOffset(a.Hull, b.Hull, out var offset) &&
                IsAtTarget(offset.Length))
            {
                foreach (var hit in a.Hull.Curve.FindMinima(b.Hull.Curve))
                    if (IsAtTarget(hit.Distance))
                        Add(a, b, hit.Start.FirstParameter, hit.Start.SecondParameter,
                            hit.End.FirstParameter, hit.End.SecondParameter, hit.HasIndependentParameters);
                return;
            }
            if (TryReadCoaxialSpans(a.Hull, b.Hull, Roundoff, out _, out _, out _, out _))
            {
                foreach (var hit in a.Hull.Curve.FindCommonNormals(b.Hull.Curve))
                    if (IsAtTarget(hit.Distance))
                        Add(a, b, hit.Start.FirstParameter, hit.Start.SecondParameter,
                            hit.End.FirstParameter, hit.End.SecondParameter);
                return;
            }
            if (a.Hull.IsLinear && SearchLinearSource(a, b))
                return;

            SearchFirstBoundary(a, b, 0);
            SearchFirstBoundary(a, b, 1);
            SearchSecondBoundary(a, b, 0);
            SearchSecondBoundary(a, b, 1);
            SearchInterior(a, b);
        }

        private void SearchFirstBoundary(IntersectionSpan a, IntersectionSpan b, double u)
        {
            if (b.IsPoint || b.IsConstantRange)
            {
                Add(a, b, u, 0, a.IsConstantRange ? 1 : u, b.IsConstantRange ? 1 : 0,
                    a.IsConstantRange && b.IsConstantRange);
                return;
            }
            var point = a.Hull.Curve.Evaluate(u);
            foreach (var hit in b.Hull.Curve.SolvePointInSpans(point, new(CurvePointQuery.Normal), b.Hull.Domain))
                if (IsAtTarget(hit.Distance))
                    Add(a, b, u, hit.Parameters.Min, a.IsConstantRange ? 1 : u, hit.Parameters.Max,
                        a.IsConstantRange && hit.IsRange);
        }

        private void SearchSecondBoundary(IntersectionSpan a, IntersectionSpan b, double v)
        {
            var point = b.Hull.Curve.Evaluate(v);
            var tangent = CurvePairExtremumSearch.NormalTangent(b, v);
            if (!tangent.TryNormalizeDirection(out var unit))
            {
                SearchDistanceToPoint(a.Hull.Domain);
                return;
            }
            foreach (var hit in a.Hull.Curve.IntersectPlane(new(point, unit), a.Hull.Domain, Roundoff))
            {
                if (hit.IsRange)
                    SearchDistanceToPoint(hit.Parameters);
                else
                    Add(a, b, hit.Parameters.Min, v, hit.Parameters.Min, v);
            }

            void SearchDistanceToPoint(ParameterInterval interval)
            {
                foreach (var hit in a.Hull.Curve.SolvePointInSpans(point, DistanceOptions(), interval))
                    Add(a, b, hit.Parameters.Min, v, hit.Parameters.Max, b.IsConstantRange ? 1 : v,
                        hit.IsRange && b.IsConstantRange);
            }
        }

        private void SearchLinearReceiver(IntersectionSpan a, IntersectionSpan b)
        {
            var line = b.Hull;
            if (a.Hull.IsLinear && a.Hull.Unit.Cross(line.Unit).Length <= Roundoff)
            {
                var firstProjection = a.Hull.Project(line.Start.OffsetFrom(a.Hull.Start));
                var lastProjection = a.Hull.Project(line.End.OffsetFrom(a.Hull.Start));
                var u0 = a.Hull.FromChord(Math.Min(firstProjection, lastProjection));
                var u1 = a.Hull.FromChord(Math.Max(firstProjection, lastProjection));
                var v0 = line.FromChord(line.Project(a.Hull.Curve.Evaluate(u0).OffsetFrom(line.Start)));
                var v1 = line.FromChord(line.Project(a.Hull.Curve.Evaluate(u1).OffsetFrom(line.Start)));
                Add(a, b, u0, v0, u1, v1);
                return;
            }
            var metric = new PointQueryMetric(line.Start, line.Unit);
            foreach (var hit in a.Hull.Curve.SolvePointInSpans(metric, DistanceOptions(), a.Hull.Domain))
            {
                if (hit.IsRange)
                {
                    foreach (var (v0, v1, u0, u1) in CurvePairExtremumSearch.ClipLineProjectionRanges(line, a.Hull.Curve, hit.Parameters, Roundoff))
                        Add(a, b, u0, v0, u1, v1);
                    SearchSecondBoundary(a, b, 0);
                    SearchSecondBoundary(a, b, 1);
                }
                else
                {
                    var fraction = hit.Point.OffsetFrom(line.Start).Dot(line.Unit) / line.Length;
                    if (fraction >= -Roundoff && fraction <= 1 + Roundoff)
                    {
                        var v = line.FromChord(Math.Clamp(fraction, 0, 1));
                        Add(a, b, hit.Parameters.Min, v, hit.Parameters.Max, v);
                    }
                }
            }
        }

        private void SearchInterior(IntersectionSpan a, IntersectionSpan b)
        {
            var pending = new Stack<(IntersectionHull First, IntersectionHull Second)>();
            pending.Push((a.Hull, b.Hull));
            while (pending.TryPop(out var cell))
            {
                if (--_remaining < 0)
                    throw new ArithmeticException("The fixed curve-pair distance search exceeded the subdivision budget.");
                var (x, y) = cell;
                if (!CurvePairExtremumSearch.MayBeStationary(y, x))
                    continue;
                var closest = ClosestChords(x, y);
                var chordError = x.Deviation + y.Deviation + _distanceFloor;
                if (closest.Distance - chordError > _target || MaximumChordDistance(x, y) + chordError < _target)
                    continue;
                if (x.Domain.Length <= RootWidth && y.Domain.Length <= RootWidth)
                {
                    Refine(a, b, x.Domain, y.Domain);
                    continue;
                }
                if (x.Domain.Length >= y.Domain.Length)
                {
                    var (left, right) = x.Bisect();
                    pending.Push((right, y));
                    pending.Push((left, y));
                }
                else
                {
                    var (left, right) = y.Bisect();
                    pending.Push((x, right));
                    pending.Push((x, left));
                }
            }
        }

        private static double MaximumChordDistance(IntersectionHull a, IntersectionHull b) =>
            Math.Max(Math.Max(a.Start.OffsetFrom(b.Start).Length, a.Start.OffsetFrom(b.End).Length),
                Math.Max(a.End.OffsetFrom(b.Start).Length, a.End.OffsetFrom(b.End).Length));

        private void Refine(IntersectionSpan a, IntersectionSpan b, ParameterInterval x, ParameterInterval y)
        {
            double[] seed = [x.Evaluate(.5), y.Evaluate(.5)];
            Span<double> found = stackalloc double[2];
            var firstJet = CurvePairExtremumSearch.Jet(a, seed[0]);
            var secondJet = CurvePairExtremumSearch.Jet(b, seed[1]);
            var offset = firstJet.Position.OffsetFrom(secondJet.Position);
            var useCommonNormal = Math.Abs(CurvePairExtremumSearch.UnitSlope(offset, firstJet.FirstDerivative)) <=
                8 * RootWidth * Math.Max(1, offset.Length);
            var stationaryMatch = useCommonNormal && Solve(useNormalEquations: true, found) && IsMatch(a, b, found[0], found[1]);
            if (stationaryMatch || Solve(useNormalEquations: false, found))
                Add(a, b, found[0], found[1], found[0], found[1]);

            bool Solve(bool useNormalEquations, Span<double> solution)
            {
                var solver = new LocalSolverNd(Evaluate, new([a.Hull.Domain, b.Hull.Domain]), new()
                {
                    DesiredAccuracy = 1e-28, MaximumIterations = 45, StepCuttingEnabled = true,
                    BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore
                });
                var result = solver.Solve(seed, 1e-14, solution);
                return result.HasSolution && x.Contains(solution[0], Roundoff) && y.Contains(solution[1], Roundoff);

                bool Evaluate(ReadOnlySpan<double> parameters, Span<double> values, DenseMatrix? jacobian,
                    ParameterDomain? domain, out LocalSystemEvaluation evaluation)
                {
                    evaluation = default;
                    var p = CurvePairExtremumSearch.Jet(a, parameters[0]);
                    var q = CurvePairExtremumSearch.Jet(b, parameters[1]);
                    var delta = p.Position.OffsetFrom(q.Position);
                    var gap = delta.Length;
                    var firstSlope = delta.Dot(p.FirstDerivative);
                    var secondSlope = delta.Dot(q.FirstDerivative);
                    values[0] = secondSlope;
                    values[1] = useNormalEquations ? firstSlope : (gap - _target) * (gap + _target);
                    if (jacobian is not null)
                    {
                        var cross = p.FirstDerivative.Dot(q.FirstDerivative);
                        jacobian[0, 0] = cross;
                        jacobian[0, 1] = delta.Dot(q.SecondDerivative) - q.FirstDerivative.LengthSquared;
                        jacobian[1, 0] = useNormalEquations
                            ? p.FirstDerivative.LengthSquared + delta.Dot(p.SecondDerivative)
                            : 2 * firstSlope;
                        jacobian[1, 1] = useNormalEquations ? -cross : -2 * secondSlope;
                    }
                    return true;
                }
            }
        }

        private CurvePointSearchOptions DistanceOptions() =>
            new(CurvePointQuery.AtDistance, DistanceTolerance: _distanceFloor) { TargetDistance = _target };

        private bool IsAtTarget(double gap) => Math.Abs(gap - _target) <= _distanceFloor;

        private bool IsMatch(IntersectionSpan a, IntersectionSpan b, double u, double v)
        {
            var offset = a.Hull.Curve.Evaluate(u).OffsetFrom(b.Hull.Curve.Evaluate(v));
            var tangent = CurvePairExtremumSearch.NormalTangent(b, v);
            return IsAtTarget(offset.Length) && Math.Abs(CurvePairExtremumSearch.UnitSlope(offset, tangent)) <= _distanceFloor;
        }

        private void Add(IntersectionSpan a, IntersectionSpan b, double u, double v, double endU, double endV, bool independent = false)
        {
            if (!IsMatch(a, b, u, v) || !IsMatch(a, b, endU, endV))
                return;
            var start = ReadCurvePairWitness(first, second, a, b, u, v);
            var end = ReadCurvePairWitness(first, second, a, b, endU, endV);
            if (_matches.Any(hit => SamePair(hit.Start, start) && SamePair(hit.End, end)))
                return;
            var gap = start.FirstPoint.OffsetFrom(start.SecondPoint).Length;
            if (!double.IsFinite(gap))
                throw new ArithmeticException("The measured curve-pair separation exceeds the finite range.");
            _matches.Add(new(start, end, gap, independent));
        }

        private bool SamePair(CurvePairWitness a, CurvePairWitness b) =>
            Math.Abs(a.FirstParameter - b.FirstParameter) <= _firstResolution &&
            Math.Abs(a.SecondParameter - b.SecondParameter) <= _secondResolution &&
            (a.FirstSide == b.FirstSide || !first.HasPointQueryBreak(a.FirstParameter)) &&
            (a.SecondSide == b.SecondSide || !second.HasPointQueryBreak(a.SecondParameter));
    }
}
