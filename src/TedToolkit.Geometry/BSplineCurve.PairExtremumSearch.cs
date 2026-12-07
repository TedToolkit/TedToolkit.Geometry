// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the global and local curve-pair extremum search in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private enum CurvePairObjective { Minimum, Maximum, Normal }

    private readonly record struct CurvePairExtremumOptions(double DistanceTolerance, double? DistanceLimit, bool SingleResult,
        CurvePairObjective Objective = CurvePairObjective.Minimum);

    private sealed partial class CurvePairExtremumSearch(BSplineCurve first, BSplineCurve second, Vector3d normal,
        CurvePairExtremumOptions options)
    {
        private const double Roundoff = 64 * PointQueryRoundoff;
        private const double RootWidth = 1d / (1 << 22);
        private static readonly CurvePointSearchOptions AllPointMinima = new(DistanceTolerance: 8);
        private readonly PointQueryMetric _metric = new(default, normal);
        private readonly ProjectionCoordinates? _frame = normal == default ? null : ProjectionCoordinates.Create(normal);
        private readonly CurvePointSearchOptions _pointOptions = options.Objective switch
        {
            CurvePairObjective.Maximum => new(CurvePointQuery.Farthest, DistanceTolerance: 8),
            CurvePairObjective.Normal => new(CurvePointQuery.Normal),
            _ => AllPointMinima
        };
        private bool Maximize => options.Objective == CurvePairObjective.Maximum;
        private bool Normals => options.Objective == CurvePairObjective.Normal;
        private readonly double _sign = options.Objective == CurvePairObjective.Maximum ? -1 : 1;
        private readonly List<(CurvePairDistanceSolution Solution, double Rank)> _candidates = [];
        private double _best;
        private double _limit;
        private double _tolerance;
        private double _firstResolution;
        private double _secondResolution;
        private int _remaining = 250_000;

        private double AcceptanceBound => Normals && !options.SingleResult
            ? double.PositiveInfinity
            : Math.Min(_limit, _best + _tolerance) + Roundoff;

        private double PruningDistanceSquared
        {
            get
            {
                var distance = Math.Clamp(_sign * AcceptanceBound, 0, 8);
                return distance * distance;
            }
        }

        public CurvePairDistanceSolution[] Run(ParameterInterval firstDomain, ParameterInterval secondDomain)
        {
            var (a, b, scale) = NormalizeCurvePair(first, second, first.Evaluate(firstDomain.Min), _metric, _frame);
            _tolerance = Math.Min(8, options.DistanceTolerance / scale);
            _firstResolution = 512 * PointQueryRoundoff * firstDomain.Length;
            _secondResolution = 512 * PointQueryRoundoff * secondDomain.Length;
            _best = Maximize ? 0 : 8;
            _limit = options.DistanceLimit is { } bound
                ? Maximize ? -Math.Max(0, bound - options.DistanceTolerance) / scale
                    : (bound + options.DistanceTolerance) / scale
                : double.PositiveInfinity;
            var treeA = CreateTree(a, firstDomain);
            var treeB = CreateTree(b, secondDomain);
            var searchMode = Normals && !options.SingleResult ? GlobalSearchMode.Find :
                Maximize ? GlobalSearchMode.MaximizeDistance : GlobalSearchMode.MinimizeDistance;
            new GlobalSolver<IntersectionSpan>().Traverse([treeA, treeB],
                new(searchMode, InitialBestSquared: searchMode == GlobalSearchMode.Find ? null : PruningDistanceSquared),
                (branch, _) =>
                {
                    SearchPair(branch[0].Data!, branch[1].Data!);
                    return searchMode == GlobalSearchMode.Find ? default : new(false, PruningDistanceSquared);
                });

            var results = _candidates.Where(candidate => candidate.Rank <= AcceptanceBound)
                .Select(candidate => candidate.Solution).OrderBy(candidate => _sign * candidate.Distance)
                .ThenBy(candidate => candidate.Start.FirstParameter).ThenBy(candidate => candidate.Start.SecondParameter).ToArray();
            var distinct = results.Where(candidate => candidate.IsRange || !results.Any(range => range.IsRange &&
                (SameWitness(candidate.Start, range.Start) || SameWitness(candidate.Start, range.End)))).ToArray();
            return options.SingleResult && distinct.Length > 1 ? [distinct[0]] : distinct;
        }

        private SpatialTree<IntersectionSpan> CreateTree(BSplineCurve curve, ParameterInterval domain)
        {
            if (!Maximize && _frame is not null)
                return curve.CreateIntersectionTree(domain, partitionLinearTurns: true);
            return CreateBoundedPairTree(curve, domain);
        }

        private void SearchPair(IntersectionSpan a, IntersectionSpan b)
        {
            var flatA = a.IsPoint || a.IsConstantRange;
            var flatB = b.IsPoint || b.IsConstantRange;
            if (flatA && flatB)
            {
                if (!Normals || IsNormal(a, b, 0, 0))
                    AddRange(a, b, 0, 0, a.IsPoint ? 0 : 1, b.IsPoint ? 0 : 1,
                        independent: a.IsConstantRange && b.IsConstantRange);
                return;
            }
            if (flatA || flatB)
            {
                SearchBoundary(a, b, flatA, 0);
                return;
            }
            if (a.Hull.IsLinear && b.Hull.IsLinear)
            {
                if (Maximize)
                {
                    AddPoint(a, b, 0, 0);
                    AddPoint(a, b, 0, 1);
                    AddPoint(a, b, 1, 0);
                    AddPoint(a, b, 1, 1);
                }
                else
                    SearchClosestLinePairs(a, b);
                return;
            }

            var overlapHull = b.Hull;
            Vector3d coincidenceOffset = default;
            if (!Maximize && _frame is null &&
                TryGetParallelPlaneOffset(a.Hull, b.Hull, out coincidenceOffset))
            {
                var curve = b.Hull.Curve;
                var controls = curve.ControlPoints.ToArray();
                for (var i = 0; i < controls.Length; i++)
                    controls[i] = controls[i].Along(coincidenceOffset, 1);
                overlapHull = new(FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights));
            }

            var same = default(SpanOverlap);
            var haveSameTrace = !Maximize && TryMatchBezierControls(a.Hull.Curve, overlapHull.Curve, Roundoff, out same);
            if (haveSameTrace && !Normals)
            {
                AddRange(a, b, 0, same.SecondStart, 1, same.SecondEnd);
                var self = a.Hull.Curve.IntersectSelf(Roundoff);
                foreach (var point in self.Points)
                {
                    AddPoint(a, b, point.FirstParameter, Map(point.SecondParameter));
                    AddPoint(a, b, point.SecondParameter, Map(point.FirstParameter));
                }
                foreach (var overlap in self.LinearOverlaps.Concat(self.CurvedOverlaps))
                {
                    AddRange(a, b, overlap.FirstParameters.Min, Map(overlap.SecondStartParameter),
                        overlap.FirstParameters.Max, Map(overlap.SecondEndParameter));
                    var reverse = overlap.SecondStartParameter > overlap.SecondEndParameter;
                    AddRange(a, b, reverse ? overlap.SecondEndParameter : overlap.SecondStartParameter,
                        Map(reverse ? overlap.FirstParameters.Max : overlap.FirstParameters.Min),
                        reverse ? overlap.SecondStartParameter : overlap.SecondEndParameter,
                        Map(reverse ? overlap.FirstParameters.Min : overlap.FirstParameters.Max));
                }
                return;

                double Map(double parameter) => same.SecondStart == 0 ? parameter : 1 - parameter;
            }

            if (Maximize && (a.Hull.IsLinear || b.Hull.IsLinear))
            {
                // Squared distance is strictly convex along a nondegenerate segment.
                var firstFixed = a.Hull.IsLinear;
                SearchBoundary(a, b, firstFixed, 0);
                SearchBoundary(a, b, firstFixed, 1);
                return;
            }

            var anchors = new List<(double First, double Second)>();
            SearchBoundary(a, b, firstFixed: true, 0, anchors, coincidenceOffset);
            SearchBoundary(a, b, firstFixed: true, 1, anchors, coincidenceOffset);
            SearchBoundary(a, b, firstFixed: false, 0, anchors, coincidenceOffset);
            SearchBoundary(a, b, firstFixed: false, 1, anchors, coincidenceOffset);
            if (a.Hull.IsLinear || b.Hull.IsLinear)
            {
                SearchAgainstLine(a, b, a.Hull.IsLinear);
                return;
            }
            if (SearchCoaxialArcs(a, b))
                return;

            var overlaps = Maximize ? [] : haveSameTrace ? [same] : FindCurvedOverlaps(a.Hull, overlapHull, anchors, Roundoff, Roundoff);
            foreach (var overlap in overlaps)
                AddRange(a, b, overlap.FirstStart, overlap.SecondStart, overlap.FirstEnd, overlap.SecondEnd);
            SearchInterior(a, b, overlaps, Normals ? BuildNormalOverlaps(a.Hull, overlapHull, overlaps) : []);
        }

        public static bool TryGetParallelPlaneOffset(IntersectionHull a, IntersectionHull b, out Vector3d offset)
        {
            offset = default;
            var tangent = default(Vector3d);
            foreach (var control in a.Curve.ControlPoints)
            {
                var displacement = control.OffsetFrom(a.Start);
                if (displacement.LengthSquared > tangent.LengthSquared)
                    tangent = displacement;
            }
            var normal = default(Vector3d);
            foreach (var control in a.Curve.ControlPoints)
            {
                var cross = tangent.Cross(control.OffsetFrom(a.Start));
                if (cross.LengthSquared > normal.LengthSquared)
                    normal = cross;
            }
            if (!normal.TryNormalizeDirection(out var axis))
                return false;
            var separation = a.Start.OffsetFrom(b.Start).Dot(axis);
            if (Math.Abs(separation) <= Roundoff || !IsInPlane(a, axis) || !IsInPlane(b, axis))
                return false;
            offset = axis.Scale(separation);
            return true;

            static bool IsInPlane(IntersectionHull hull, Vector3d axis)
            {
                foreach (var control in hull.Curve.ControlPoints)
                {
                    if (Math.Abs(control.OffsetFrom(hull.Start).Dot(axis)) > Roundoff)
                        return false;
                }
                return true;
            }
        }

        private bool SearchCoaxialArcs(IntersectionSpan a, IntersectionSpan b)
        {
            if (!TryReadCoaxialSpans(a.Hull, b.Hull, Roundoff, out var centerA, out var radiusA, out var centerB, out var radiusB))
                return false;

            if (Normals)
            {
                var same = SearchAlignment(radiusA);
                var opposite = SearchAlignment(-radiusA);
                return same && opposite;
            }
            return SearchAlignment(_sign * radiusA);

            bool SearchAlignment(double targetRadius)
            {
                var curve = b.Hull.Curve;
                var controls = new Point3d[curve.ControlPoints.Length];
                for (var i = 0; i < controls.Length; i++)
                    controls[i] = centerA.Along(curve.ControlPoints[i].OffsetFrom(centerB).Divide(radiusB), targetRadius);
                var aligned = new IntersectionHull(FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights));
                var anchors = new List<(double First, double Second)>();
                foreach (var endpoint in new[] { 0d, 1d })
                {
                    foreach (var hit in aligned.Curve.SolvePointInSpans(a.Hull.Curve.Evaluate(endpoint), AllPointMinima, aligned.Domain))
                        if (hit.Distance <= Roundoff && !hit.IsRange)
                            anchors.Add((endpoint, hit.Parameters.Min));
                    foreach (var hit in a.Hull.Curve.SolvePointInSpans(aligned.Curve.Evaluate(endpoint), AllPointMinima, a.Hull.Domain))
                        if (hit.Distance <= Roundoff && !hit.IsRange)
                            anchors.Add((hit.Parameters.Min, endpoint));
                }
                var overlaps = FindCurvedOverlaps(a.Hull, aligned, anchors, Roundoff, Roundoff);
                foreach (var overlap in overlaps)
                    AddRange(a, b, overlap.FirstStart, overlap.SecondStart, overlap.FirstEnd, overlap.SecondEnd);
                return overlaps.Count > 0 || anchors.Count < 2 || anchors.All(pair => Math.Abs(pair.First - anchors[0].First) <= Roundoff ||
                    Math.Abs(pair.Second - anchors[0].Second) <= Roundoff);
            }
        }

        private void SearchClosestLinePairs(IntersectionSpan a, IntersectionSpan b)
        {
            var result = ClosestChords(a.Hull, b.Hull);
            var first = a.Hull.Project(b.Hull.Start.OffsetFrom(a.Hull.Start));
            var last = a.Hull.Project(b.Hull.End.OffsetFrom(a.Hull.Start));
            var u0 = Math.Min(first, last);
            var u1 = Math.Max(first, last);
            var parallelRange = u1 - u0 > Roundoff && a.Hull.Unit.Cross(b.Hull.Unit).Length <= Roundoff;
            if (!result.IsRange && !parallelRange)
            {
                AddPoint(a, b, a.Hull.FromChord(result.First), b.Hull.FromChord(result.Second));
                return;
            }

            var start = a.Hull.Start.Along(a.Hull.Chord, u0);
            var end = a.Hull.Start.Along(a.Hull.Chord, u1);
            var v0 = b.Hull.Project(start.OffsetFrom(b.Hull.Start));
            var v1 = b.Hull.Project(end.OffsetFrom(b.Hull.Start));
            AddRange(a, b, a.Hull.FromChord(u0), b.Hull.FromChord(v0), a.Hull.FromChord(u1), b.Hull.FromChord(v1));
        }

        private void SearchAgainstLine(IntersectionSpan a, IntersectionSpan b, bool firstLinear)
        {
            var line = (firstLinear ? a : b).Hull;
            var curve = (firstLinear ? b : a).Hull;
            var metric = new PointQueryMetric(line.Start, line.Unit);
            foreach (var hit in curve.Curve.SolvePointInSpans(metric, Normals ? _pointOptions : AllPointMinima, curve.Domain))
            {
                if (Normals && hit.IsRange)
                {
                    AddLineNormalRanges(a, b, firstLinear, hit.Parameters);
                    continue;
                }
                var u = hit.Parameters.Min;
                var fraction = hit.Point.OffsetFrom(line.Start).Dot(line.Unit) / line.Length;
                if (Normals ? fraction < -Roundoff || fraction > 1 + Roundoff : fraction <= 0 || fraction >= 1)
                    continue;
                var v = line.FromChord(Math.Clamp(fraction, 0, 1));
                if (firstLinear)
                    AddPoint(a, b, v, u);
                else
                    AddPoint(a, b, u, v);
            }
        }

        private void SearchBoundary(IntersectionSpan a, IntersectionSpan b, bool firstFixed, double parameter,
            List<(double First, double Second)>? anchors = null, Vector3d coincidenceOffset = default)
        {
            var fixedSpan = firstFixed ? a : b;
            var freeSpan = firstFixed ? b : a;
            var fixedPoint = fixedSpan.Hull.Curve.Evaluate(parameter);
            foreach (var candidate in freeSpan.Hull.Curve.SolvePointInSpans(fixedPoint, _pointOptions, freeSpan.Hull.Domain))
            {
                var u = firstFixed ? parameter : candidate.Parameters.Min;
                var v = firstFixed ? candidate.Parameters.Min : parameter;
                if (anchors is not null)
                {
                    var pairedOffset = firstFixed ? fixedPoint.OffsetFrom(candidate.Point) : candidate.Point.OffsetFrom(fixedPoint);
                    if (pairedOffset.Subtract(coincidenceOffset).Length <= Roundoff)
                        anchors.Add((u, v));
                }
                if (fixedSpan.IsConstantRange || candidate.IsRange)
                {
                    var endFixed = fixedSpan.IsConstantRange ? 1 : parameter;
                    var endFree = candidate.Parameters.Max;
                    if (Normals && candidate.IsRange && !fixedSpan.IsConstantRange)
                        SearchNormalBoundaryRange(a, b, firstFixed, parameter, candidate.Parameters);
                    else if (IsAccepted(a, b, u, v) &&
                        IsAccepted(a, b, firstFixed ? endFixed : endFree, firstFixed ? endFree : endFixed))
                        AddRange(a, b, u, v, firstFixed ? endFixed : endFree, firstFixed ? endFree : endFixed,
                            independent: fixedSpan.IsConstantRange && candidate.IsRange);
                }
                else
                    AddPoint(a, b, u, v);
            }
        }

        private void SearchInterior(IntersectionSpan a, IntersectionSpan b, List<SpanOverlap> overlaps, NormalOverlap[] normalOverlaps)
        {
            var pending = new Stack<(IntersectionHull First, IntersectionHull Second)>();
            pending.Push((a.Hull, b.Hull));
            while (pending.TryPop(out var box))
            {
                if (--_remaining < 0)
                    throw new ArithmeticException("The curve-pair stationary search exceeded the subdivision budget.");
                var (x, y) = box;
                if (Normals ? normalOverlaps.Any(overlap => IsCoveredByNormalOverlap(x, y, overlap))
                    : overlaps.Any(range => x.Domain.IsContainedBy(range.First, Roundoff) &&
                                            y.Domain.IsContainedBy(range.Second, Roundoff)))
                    continue;
                var chords = Maximize ? default : ClosestChords(x, y);
                var optimistic = Maximize ? -x.Bounds.MaximumDistanceTo(y.Bounds)
                    : Math.Max(0, chords.Distance - x.Deviation - y.Deviation);
                if (optimistic > AcceptanceBound || !MayBeStationary(x, y) || !MayBeStationary(y, x) ||
                    Maximize && (!CanHaveInteriorMaximum(x, -optimistic) || !CanHaveInteriorMaximum(y, -optimistic)))
                    continue;

                if (x.Domain.Length <= RootWidth && y.Domain.Length <= RootWidth)
                {
                    RefineStationary(a, b, x, y, Maximize ? .5 : chords.First, Maximize ? .5 : chords.Second);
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

        private static bool CanHaveInteriorMaximum(IntersectionHull hull, double gapUpper)
        {
            if (hull.Length == 0)
                return true;
            var curve = hull.Curve;
            var weights = curve.Weights;
            var controls = new Vector3d[curve.ControlPoints.Length];
            var edges = new Vector3d[curve.Degree];
            var scaledWeights = new double[weights.Length];
            var weightScale = MaximumControlMagnitude(weights);
            var minWeight = 1d;
            for (var i = 0; i < controls.Length; i++)
            {
                var weight = weights.IsEmpty ? 1 : weights[i] / weightScale;
                if (weight == 0)
                    return true;
                controls[i] = curve.ControlPoints[i].OffsetFrom(hull.Start).Scale(weight);
                minWeight = Math.Min(minWeight, weight);
                if (!weights.IsEmpty)
                    scaledWeights[i] = weight;
            }
            for (var i = 0; i < edges.Length; i++)
                edges[i] = controls[i + 1].Subtract(controls[i]);
            var velocity = weights.IsEmpty ? edges : RationalVelocity(controls, scaledWeights, edges, new double[controls.Length]);

            var speedLower = double.PositiveInfinity;
            var numeratorUpper = 0d;
            var numeratorDerivativeUpper = 0d;
            for (var i = 0; i < velocity.Length; i++)
            {
                speedLower = Math.Min(speedLower, velocity[i].Dot(hull.Unit));
                numeratorUpper = Math.Max(numeratorUpper, velocity[i].Length);
                if (i > 0)
                    numeratorDerivativeUpper = Math.Max(numeratorDerivativeUpper,
                        velocity[i].Subtract(velocity[i - 1]).Length * (velocity.Length - 1));
            }
            var error = Roundoff * (1 + numeratorUpper) * curve.Degree;
            speedLower = Math.Max(0, speedLower - error) * curve.Degree;
            if (speedLower == 0)
                return true;
            var weightDerivativeUpper = 0d;
            for (var i = 1; i < scaledWeights.Length; i++)
                weightDerivativeUpper = Math.Max(weightDerivativeUpper, Math.Abs(scaledWeights[i] - scaledWeights[i - 1]) * curve.Degree);
            // P' = p V/W², where V is the rational derivative numerator and max(W) is one.
            // Bound |P''| from the derivative of that quotient. A positive lower bound on
            // |P'|² + (P-Q)·P'' excludes a maximum with this parameter in the interior.
            var accelerationUpper = curve.Degree / (minWeight * minWeight) *
                (numeratorDerivativeUpper + error + 2 * (numeratorUpper + error) * weightDerivativeUpper / minWeight);
            return !double.IsFinite(accelerationUpper) || speedLower * speedLower <= (gapUpper + Roundoff) * accelerationUpper;
        }

        public static bool MayBeStationary(IntersectionHull curve, IntersectionHull other)
        {
            var low = curve.Bounds.Min.OffsetFrom(other.Bounds.Max);
            var high = curve.Bounds.Max.OffsetFrom(other.Bounds.Min);
            var floor = Roundoff * Math.Max(low.MaximumMagnitude, high.MaximumMagnitude) + Roundoff;
            var hasNegative = false;
            var hasPositive = false;
            var points = curve.Curve.ControlPoints;
            // Positive rational Bézier weights keep tangents in the cone of the ordered control edges.
            for (var i = 1; i < points.Length; i++)
            {
                if (!points[i].OffsetFrom(points[i - 1]).TryNormalizeDirection(out var unit))
                    continue;
                var min = ExtremeDot(unit, low, high);
                var max = ExtremeDot(unit, high, low);
                hasNegative |= min <= floor;
                hasPositive |= max >= -floor;
                if (hasNegative && hasPositive)
                    return true;
            }
            return !hasNegative && !hasPositive;

            static double ExtremeDot(Vector3d d, Vector3d a, Vector3d b) =>
                d.X * (d.X >= 0 ? a.X : b.X) + d.Y * (d.Y >= 0 ? a.Y : b.Y) + d.Z * (d.Z >= 0 ? a.Z : b.Z);
        }

        private void RefineStationary(IntersectionSpan a, IntersectionSpan b, IntersectionHull boxA, IntersectionHull boxB,
            double fractionA, double fractionB)
        {
            // Solve on the original pieces so a subdivision edge cannot act as a constraint.
            var solver = new LocalSolverNd(Evaluate, new([a.Hull.Domain, b.Hull.Domain]), new()
            {
                DesiredAccuracy = 1e-28, MaximumIterations = 35, StepCuttingEnabled = true,
                BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore,
            });
            Span<double> found = stackalloc double[2];
            var result = solver.Solve([boxA.Domain.Evaluate(fractionA), boxB.Domain.Evaluate(fractionB)], 1e-14, found);
            if (result.HasSolution && boxA.Domain.Contains(found[0], Roundoff) && boxB.Domain.Contains(found[1], Roundoff))
            {
                var gap = a.Hull.Curve.Evaluate(found[0]).OffsetFrom(b.Hull.Curve.Evaluate(found[1])).Length;
                if (!Maximize && gap <= Roundoff && !HaveTransverseCones(boxA, boxB))
                {
                    // The closest-point equations lose rank at a zero-gap tangency.
                    // Reuse the equal-position and equal-tangent refinement at that contact.
                    var contacts = new List<IntersectionCandidate>();
                    new IntersectionPairSolver(a, b, Roundoff, Roundoff, contacts).SolveTangentNeighborhood(boxA, boxB);
                    foreach (var candidate in contacts)
                    {
                        var hit = candidate.Hit;
                        var u = (hit.FirstParameter - a.Domain.Min) / a.Domain.Length;
                        var v = (hit.SecondParameter - b.Domain.Min) / b.Domain.Length;
                        if (hit.Contact.Kind != CurveIntersectionContactKind.Tangent || !IsAccepted(a, b, u, v))
                            continue;
                        AddRange(a, b, u, v, u, v);
                        return;
                    }
                }
                AddPoint(a, b, found[0], found[1]);
            }

            bool Evaluate(ReadOnlySpan<double> parameters, Span<double> values, DenseMatrix? jacobian, ParameterDomain? domain,
                out LocalSystemEvaluation evaluation)
            {
                evaluation = default;
                var p = Jet(a, parameters[0]);
                var q = Jet(b, parameters[1]);
                var offset = p.Position.OffsetFrom(q.Position);
                values[0] = offset.Dot(p.FirstDerivative);
                values[1] = -offset.Dot(q.FirstDerivative);
                if (jacobian is not null)
                {
                    jacobian[0, 0] = p.FirstDerivative.LengthSquared + offset.Dot(p.SecondDerivative);
                    jacobian[1, 1] = q.FirstDerivative.LengthSquared - offset.Dot(q.SecondDerivative);
                    jacobian[0, 1] = jacobian[1, 0] = -p.FirstDerivative.Dot(q.FirstDerivative);
                }
                return true;
            }
        }

        private bool IsExtremum(IntersectionSpan a, IntersectionSpan b, double u, double v)
        {
            var p = Jet(a, u);
            var q = Jet(b, v);
            if (!IsExtremumAlong(a, u, p, q.Position) || !IsExtremumAlong(b, v, q, p.Position))
                return false;
            var delta = p.Position.OffsetFrom(q.Position);
            var interiorA = u is > 0 and < 1;
            var interiorB = v is > 0 and < 1;
            var floor = Roundoff * Math.Max(1, delta.Length);
            if ((!interiorA && Math.Abs(UnitSlope(delta, p.FirstDerivative)) > floor) ||
                (!interiorB && Math.Abs(UnitSlope(delta, q.FirstDerivative)) > floor))
                return true;

            var xx = p.FirstDerivative.LengthSquared + delta.Dot(p.SecondDerivative);
            var yy = q.FirstDerivative.LengthSquared - delta.Dot(q.SecondDerivative);
            var xy = -_sign * p.FirstDerivative.Dot(q.FirstDerivative);
            if (!interiorA && !interiorB && xy * (u == v ? 1 : -1) >= 0)
                return true;
            return xy * xy - xx * yy <= Roundoff * (Math.Abs(xx * yy) + xy * xy);
        }

        private bool IsExtremumAlong(IntersectionSpan span, double t, CurveDerivatives3d jet, Point3d other)
        {
            if (span.IsPoint || span.IsConstantRange)
                return true;
            var offset = jet.Position.OffsetFrom(other);
            var floor = Roundoff * Math.Max(1, offset.Length);
            var slope = _sign * UnitSlope(offset, jet.FirstDerivative);
            if (t > 0 && slope > floor || t < 1 && slope < -floor)
                return false;

            if (Math.Abs(slope) <= floor && !HasExtremumCurvature(jet, offset))
                return false;

            if (span.Across(t) is not { } adjacent)
                return true;
            var continuation = Jet(adjacent, 1 - t);
            if (continuation.Position.OffsetFrom(jet.Position).Length > Roundoff)
                return true;
            var nextSlope = _sign * UnitSlope(offset, continuation.FirstDerivative);
            return (t == 0 ? nextSlope <= floor : nextSlope >= -floor) &&
                (Math.Abs(nextSlope) > floor || HasExtremumCurvature(continuation, offset));
        }

        private bool HasExtremumCurvature(CurveDerivatives3d jet, Vector3d offset)
        {
            var square = jet.FirstDerivative.LengthSquared;
            var curvature = offset.Dot(jet.SecondDerivative);
            return _sign * (square + curvature) >= -Roundoff * (square + Math.Abs(curvature));
        }

        public static double UnitSlope(Vector3d offset, Vector3d derivative) =>
            derivative.TryNormalizeDirection(out var direction) ? offset.Dot(direction) : 0;

        public static CurveDerivatives3d Jet(IntersectionSpan span, double parameter)
        {
            Span<Vector3d> derivatives = stackalloc Vector3d[2];
            var point = span.Hull.Curve.EvaluateDerivatives(Math.Clamp(parameter, 0, 1), derivatives,
                parameter >= 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            return new(point, derivatives[0], derivatives[1]);
        }

        private void AddPoint(IntersectionSpan a, IntersectionSpan b, double u, double v)
        {
            if (IsAccepted(a, b, u, v))
                AddRange(a, b, u, v, u, v);
        }

        private bool IsAccepted(IntersectionSpan a, IntersectionSpan b, double u, double v) =>
            Normals ? IsNormal(a, b, u, v) : IsExtremum(a, b, u, v);

        private void AddRange(IntersectionSpan a, IntersectionSpan b, double u, double v, double uEnd, double vEnd,
            bool independent = false)
        {
            var rank = _sign * a.Hull.Curve.Evaluate(u).OffsetFrom(b.Hull.Curve.Evaluate(v)).Length;
            if (rank > AcceptanceBound)
                return;
            var start = ReadCurvePairWitness(first, second, a, b, u, v);
            var end = u == uEnd && v == vEnd ? start : ReadCurvePairWitness(first, second, a, b, uEnd, vEnd);
            var distance = _metric.Between(start.FirstPoint, start.SecondPoint).Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The curve-pair gap exceeds the finite coordinate range.");
            var solution = new CurvePairDistanceSolution(start, end, distance, independent);
            _best = Math.Min(_best, rank);
            for (var i = 0; i < _candidates.Count; i++)
            {
                var previous = _candidates[i];
                if (!SameWitness(previous.Solution.Start, start) || !SameWitness(previous.Solution.End, end))
                    continue;
                if (rank < previous.Rank)
                    _candidates[i] = (solution, rank);
                return;
            }
            _candidates.Add((solution, rank));
        }

        private bool SameWitness(CurvePairWitness a, CurvePairWitness b)
        {
            return Math.Abs(a.FirstParameter - b.FirstParameter) <= _firstResolution &&
                   Math.Abs(a.SecondParameter - b.SecondParameter) <= _secondResolution &&
                   (a.FirstSide == b.FirstSide || !first.HasPointQueryBreak(a.FirstParameter)) &&
                   (a.SecondSide == b.SecondSide || !second.HasPointQueryBreak(a.SecondParameter));
        }
    }
}
