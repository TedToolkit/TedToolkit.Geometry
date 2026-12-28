namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private readonly record struct IntersectionCandidate(SplineCurveIntersection Hit,
        double FirstResolution, double SecondResolution, double SpatialResolution, int Preference);

    private sealed partial class IntersectionPairSolver(IntersectionSpan first, IntersectionSpan second, double limit,
        double worldRoundoff, List<IntersectionCandidate> hits)
    {
        private readonly double _scale = Math.Max(first.Hull.Bounds.MaximumLength, second.Hull.Bounds.MaximumLength);

        private PairJetEvaluator? _firstJet;
        private PairJetEvaluator? _secondJet;

        private PairJetEvaluator FirstJet => _firstJet ??= new(first.Hull.Curve);
        private PairJetEvaluator SecondJet => _secondJet ??= new(second.Hull.Curve);

        public double LastDistance { get; private set; }

        public void SolveAgainstLine(bool firstLinear)
        {
            var line = (firstLinear ? first : second).Hull;
            var curved = (firstLinear ? second : first).Hull;
            var metric = new PointQueryMetric(line.Start, line.Unit);
            var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, limit);
            foreach (var candidate in curved.Curve.SolvePointInSpans(metric, options, curved.Domain))
            {
                if (candidate.IsRange)
                    continue;
                var curvedParameter = candidate.Parameters.Min;
                if (candidate.Distance > worldRoundoff && curvedParameter is > 0 and < 1)
                {
                    var refined = new LocalSolver1d(EvaluateLineGap, 12).Solve(curvedParameter, 1e-18,
                        curved.Domain, desiredAccuracy: 1e-27);
                    if (refined.HasSolution && Math.Abs(refined.Parameter - curvedParameter) < .001)
                        curvedParameter = refined.Parameter;
                }
                var position = curved.Curve.Evaluate(curvedParameter);
                var projection = position.OffsetFrom(line.Start).Dot(line.Unit) / line.Length;
                if (projection < 0 || projection > 1)
                    continue;
                var parameter = line.FromChord(projection);
                if (firstLinear)
                    Add(parameter, curvedParameter);
                else
                    Add(curvedParameter, parameter);
            }
            bool EvaluateLineGap(double parameter, bool signalErrors, out LocalFunctionSample sample)
            {
                var jet = (firstLinear ? SecondJet : FirstJet).Evaluate(parameter);
                var offset = Perpendicular(jet.Position.OffsetFrom(line.Start).Divide(_scale));
                var velocity = Perpendicular(jet.FirstDerivative.Divide(_scale));
                var acceleration = Perpendicular(jet.SecondDerivative.Divide(_scale));
                sample = new(offset.Dot(velocity), velocity.LengthSquared + offset.Dot(acceleration));
                return true;
            }

            Vector3d Perpendicular(Vector3d vector) => vector.Subtract(line.Unit.Scale(vector.Dot(line.Unit)));
        }

        public void SolveFixedParameter(bool firstFixed, double parameter, List<(double First, double Second)>? anchors = null)
        {
            if (first.IsPoint && second.IsPoint)
            {
                Add(0, 0);
                return;
            }
            var fixedSpan = firstFixed ? first : second;
            var freeSpan = firstFixed ? second : first;
            var position = fixedSpan.Hull.Curve.Evaluate(parameter);
            var options = new CurvePointSearchOptions(CurvePointQuery.Intersect, limit);
            foreach (var candidate in freeSpan.Hull.Curve.SolvePointInSpans(position, options, freeSpan.Hull.Domain))
            {
                if (candidate.IsRange)
                    continue;
                var pair = firstFixed ? (parameter, candidate.Parameters.Min) : (candidate.Parameters.Min, parameter);
                anchors?.Add(pair);
                Add(pair.Item1, pair.Item2);
            }
        }

        public bool Solve(IntersectionHull boxFirst, IntersectionHull boxSecond, double startFirst, double startSecond)
        {
            var solver = new LocalSolverNd(Evaluate, new([boxFirst.Domain, boxSecond.Domain]),
                new() { DesiredAccuracy = 1e-27, MaximumIterations = 48, StepCuttingEnabled = true, BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore });
            Span<double> destination = stackalloc double[2];
            solver.Solve([startFirst, startSecond], 1e-23, destination);
            return Add(boxFirst.Domain.Clamp(destination[0]), boxSecond.Domain.Clamp(destination[1]));
        }

        private bool Evaluate(ReadOnlySpan<double> parameters, Span<double> equations, DenseMatrix? jacobian, ParameterDomain? domain,
            out LocalSystemEvaluation evaluation)
        {
            evaluation = default;
            var a = FirstJet.Evaluate(Math.Clamp(parameters[0], 0, 1));
            var b = SecondJet.Evaluate(Math.Clamp(parameters[1], 0, 1));
            var gap = a.Position.OffsetFrom(b.Position).Divide(_scale);
            var da = a.FirstDerivative.Divide(_scale);
            var db = b.FirstDerivative.Divide(_scale);
            equations[0] = gap.Dot(da);
            equations[1] = -gap.Dot(db);
            if (jacobian is not null)
            {
                jacobian[0, 0] = da.LengthSquared + gap.Dot(a.SecondDerivative.Divide(_scale));
                jacobian[1, 1] = db.LengthSquared - gap.Dot(b.SecondDerivative.Divide(_scale));
                jacobian[0, 1] = jacobian[1, 0] = -da.Dot(db);
            }
            return true;
        }

        public bool Add(double u, double v, bool isTangentCenter = false)
        {
            var t = first.Domain.Evaluate(u);
            var s = second.Domain.Evaluate(v);
            var sameSource = ReferenceEquals(first.Source, second.Source);
            if (sameSource && t == s)
                return false;
            if (!first.IsPoint)
                u = t == first.Domain.Min ? 0 : t == first.Domain.Max ? 1 : u;
            if (!second.IsPoint)
                v = s == second.Domain.Min ? 0 : s == second.Domain.Max ? 1 : v;
            var firstSide = first.Side(u);
            var secondSide = second.Side(v);
            var a = FirstJet.Evaluate(u) with { Position = first.Source.Evaluate(t, firstSide) };
            var b = SecondJet.Evaluate(v) with { Position = second.Source.Evaluate(s, secondSide) };
            var gap = a.Position.OffsetFrom(b.Position);
            var distance = gap.Length;
            if (distance > limit)
                return false;
            if (sameSource && first.Domain.Max == second.Domain.Min && distance <= worldRoundoff)
            {
                // A subdivision boundary is a single source point. A shallow tangent can produce
                // a wider parameter band whose two positions still round to that boundary.
                var leftEnd = first.Hull.End;
                var rightStart = second.Hull.Start;
                if (leftEnd.OffsetFrom(rightStart).Length <= worldRoundoff &&
                    a.Position.OffsetFrom(leftEnd).Length <= worldRoundoff &&
                    b.Position.OffsetFrom(rightStart).Length <= worldRoundoff)
                    return false;
            }

            var stationarity = Math.Max(worldRoundoff, 48 * PointQueryRoundoff * _scale);
            if (distance > worldRoundoff && u is > 0 and < 1 && v is > 0 and < 1 &&
                !VerifyReducedStationarity(a.FirstDerivative, b.FirstDerivative, gap))
                return false;
            if (distance > stationarity)
            {
                if (!VerifyDirection(first, u, a, gap, stationarity) ||
                    !VerifyDirection(second, v, b, gap.Scale(-1), stationarity) ||
                    !IsMinimum(u, v, a, b, gap))
                    return false;
            }
            if (!CurveIntersectionContact.TryClassify(a, b, limit, out var contact))
                throw new ArithmeticException("The curve intersection contact cannot be classified at the available precision.");
            var hit = new SplineCurveIntersection(t, s, firstSide, secondSide, a.Position, b.Position, distance, contact);
            var resolution = ConditionedResolution(a, b);
            var preference = isTangentCenter ? 1 : 0;
            if (distance <= worldRoundoff)
            {
                preference += first.IsQueryBoundary(u) ? 2 : 0;
                preference += second.IsQueryBoundary(v) ? 2 : 0;
            }
            var candidate = new IntersectionCandidate(hit, ParameterRoundoff(first.Domain, t, a.FirstDerivative, resolution),
                ParameterRoundoff(second.Domain, s, b.FirstDerivative, resolution), Math.Max(stationarity, resolution), preference);
            LastDistance = distance;
            for (var i = 0; i < hits.Count; i++)
            {
                var previous = hits[i];
                if (Math.Abs(t - previous.Hit.FirstParameter) > Math.Max(previous.FirstResolution, candidate.FirstResolution) ||
                    Math.Abs(s - previous.Hit.SecondParameter) > Math.Max(previous.SecondResolution, candidate.SecondResolution))
                    continue;
                var firstGap = a.Position.OffsetFrom(previous.Hit.FirstPoint).Length;
                var secondGap = b.Position.OffsetFrom(previous.Hit.SecondPoint).Length;
                // Equal parameters with distinct positions at a full knot belong to separate traces.
                if (t == previous.Hit.FirstParameter && firstSide != previous.Hit.FirstSide && firstGap > stationarity ||
                    s == previous.Hit.SecondParameter && secondSide != previous.Hit.SecondSide && secondGap > stationarity ||
                    Math.Max(firstGap, secondGap) > Math.Max(previous.SpatialResolution, candidate.SpatialResolution))
                    continue;
                if (candidate.Preference > previous.Preference ||
                    candidate.Preference == previous.Preference && distance < previous.Hit.Distance)
                    hits[i] = candidate;
                return true;
            }
            hits.Add(candidate);
            return true;
        }

        private bool IsMinimum(double u, double v, CurveDerivatives3d a, CurveDerivatives3d b, Vector3d gap)
        {
            var da = a.FirstDerivative.Divide(_scale);
            var db = b.FirstDerivative.Divide(_scale);
            var normalizedGap = gap.Divide(_scale);
            var xx = da.LengthSquared + normalizedGap.Dot(a.SecondDerivative.Divide(_scale));
            var yy = db.LengthSquared - normalizedGap.Dot(b.SecondDerivative.Divide(_scale));
            if (u is > 0 and < 1 && xx < 0 || v is > 0 and < 1 && yy < 0)
                return false;
            if (u is 0 or 1 || v is 0 or 1)
                return true;
            var xy = da.Dot(db);
            return xx * yy - xy * xy >= -64 * PointQueryRoundoff * Math.Max(xx * yy, xy * xy);
        }

        private static bool VerifyDirection(IntersectionSpan span, double local, CurveDerivatives3d jet,
            Vector3d gap, double stationarity)
        {
            if (span.IsPoint)
                return true;
            var slope = TangentSlope(jet.FirstDerivative, gap);
            if (local == 0 && slope < -stationarity || local == 1 && slope > stationarity ||
                local is > 0 and < 1 && Math.Abs(slope) > stationarity)
                return false;
            if (span.Across(local) is not { } adjacent)
                return true;
            var next = local == 0 ? 1d : 0d;
            var other = ReadPairJet(adjacent.Hull.Curve, next);
            if (jet.Position.OffsetFrom(other.Position).Length > stationarity)
                return true;
            var across = TangentSlope(other.FirstDerivative, gap);
            return local == 0 ? across <= stationarity : -stationarity <= across;
        }

        private static double TangentSlope(Vector3d tangent, Vector3d gap) =>
            tangent.TryNormalizeDirection(out var direction) ? direction.Dot(gap) : 0;

        private static double ParameterRoundoff(ParameterInterval interval, double parameter, Vector3d derivative, double spatialResolution)
        {
            var resolution = 128 * PointQueryRoundoff * Math.Max(interval.Length, Math.Abs(parameter));
            var speed = derivative.Length;
            if (speed == 0)
                return resolution;
            // A change below spatial coordinate resolution may span several parameter ulps.
            var widthFraction = Math.Min(1e-3, spatialResolution / speed);
            return Math.Max(resolution, widthFraction * interval.Length);
        }

        private static CurveDerivatives3d ReadPairJet(BSplineCurve curve, double parameter)
        {
            Span<Vector3d> derivatives = stackalloc Vector3d[2];
            var position = curve.EvaluateDerivatives(parameter, derivatives, parameter == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            return new(position, derivatives[0], derivatives[1]);
        }
    }
}
