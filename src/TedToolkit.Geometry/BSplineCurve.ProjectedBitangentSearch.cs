// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts projected tangent predicates and refinement in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private sealed class ProjectedBitangentSearch(BSplineCurve first, BSplineCurve second, Vector3d normal, double distanceTolerance)
    {
        private const double Roundoff = 128 * PointQueryRoundoff;
        private const double RootWidth = 1d / (1 << 16);
        private static readonly ParameterInterval UnitInterval = new(0, 1);
        private readonly PointQueryMetric _metric = new(default, normal);
        private readonly ProjectionCoordinates _frame = ProjectionCoordinates.Create(normal);
        private readonly List<ProjectedBitangent> _contacts = [];
        private double _scale;
        private double _minimumGap;
        private double _uResolution;
        private double _vResolution;
        private int _remaining = 200_000;

        public ProjectedBitangent[] Run(ParameterInterval domainA, ParameterInterval domainB)
        {
            var (a, b, scale) = ProjectCurvePair(first, second, first.Evaluate(domainA.Min), _metric);
            _scale = scale;
            _minimumGap = Math.Max(Roundoff, distanceTolerance / scale);
            _uResolution = 2048 * PointQueryRoundoff * domainA.Length;
            _vResolution = 2048 * PointQueryRoundoff * domainB.Length;
            var spansA = GetProjectedPairSpans(a, domainA, partitionLinearTurns: true);
            var spansB = GetProjectedPairSpans(b, domainB, partitionLinearTurns: true);
            foreach (var spanA in spansA)
                foreach (var spanB in spansB)
                    SearchPair(spanA, spanB);

            return _contacts.Where(contact => contact.IsRange || !_contacts.Any(range => range.IsRange &&
                    range.FirstParameters.Contains(contact.Witness.FirstParameter, _uResolution) &&
                    range.SecondParameters.Contains(contact.Witness.SecondParameter, _vResolution) &&
                    SameLine(range, contact)))
                .OrderBy(contact => contact.FirstParameters.Min).ThenBy(contact => contact.SecondParameters.Min)
                .ThenBy(contact => contact.Witness.FirstSide).ThenBy(contact => contact.Witness.SecondSide).ToArray();
        }

        private void SearchPair(IntersectionSpan a, IntersectionSpan b)
        {
            if (a.IsConstantRange || b.IsConstantRange || !MayHaveDistinctPositions(a.Hull, b.Hull))
                return;
            if (a.IsPoint && b.IsPoint)
            {
                AddContact(a, b, new(0), new(0));
                return;
            }
            if (a.IsPoint || b.IsPoint)
            {
                SearchAlongTangent(a, b, a.IsPoint, new(0));
                return;
            }
            if (a.Hull.IsLinear || b.Hull.IsLinear)
            {
                SearchAlongTangent(a, b, a.Hull.IsLinear, UnitInterval);
                return;
            }
            if (TryReadCircularSpan(a.Hull, Roundoff, out var centerA, out var radiusA) &&
                TryReadCircularSpan(b.Hull, Roundoff, out var centerB, out var radiusB) &&
                centerA.OffsetFrom(centerB).Length <= Roundoff * Math.Max(radiusA, radiusB))
                return;

            foreach (var u in FixedTangents(a))
                SearchAlongTangent(a, b, firstFixed: true, new(u));
            foreach (var v in FixedTangents(b))
                SearchAlongTangent(a, b, firstFixed: false, new(v));

            var sameTrace = TryMatchBezierControls(a.Hull.Curve, b.Hull.Curve, Roundoff, out var match);
            if (sameTrace && HasStrictlyOrderedTangents(a.Hull.Curve))
                return;
            SearchInterior(a, b, sameTrace ? match.SecondStart != 0 : null);
        }

        private IEnumerable<double> FixedTangents(IntersectionSpan span)
        {
            var size = span.Hull.Bounds.Size;
            var axis = size.X >= size.Y && size.X >= size.Z ? new Vector3d(1, 0, 0) :
                size.Y >= size.Z ? new Vector3d(0, 1, 0) : new Vector3d(0, 0, 1);
            foreach (var parameter in CoordinateStationaryParameters(span.Hull.Curve, axis))
            {
                if (parameter is 0 or 1 || ReadJet(span.Hull.Curve, parameter).FirstDerivative.Length <=
                    Roundoff * span.Hull.Bounds.MaximumLength)
                    yield return parameter;
            }
        }

        private void SearchAlongTangent(IntersectionSpan a, IntersectionSpan b, bool firstFixed, ParameterInterval fixedRange)
        {
            var fixedSpan = firstFixed ? a : b;
            var freeSpan = firstFixed ? b : a;
            var fixedParameter = fixedRange.Min;
            if (!TryTangent(fixedSpan, fixedParameter, out var direction))
                return;
            var position = fixedSpan.Hull.Curve.Evaluate(fixedParameter);
            var lineNormal = new Vector3d(-direction.Y, direction.X, 0);
            if (freeSpan.Hull.IsLinear)
            {
                if (Math.Abs(Det(direction, freeSpan.Hull.Unit)) <= Roundoff &&
                    Math.Abs(freeSpan.Hull.Start.OffsetFrom(position).Dot(lineNormal)) <= Roundoff)
                    AddContact(a, b, firstFixed ? fixedRange : UnitInterval, firstFixed ? UnitInterval : fixedRange);
                return;
            }

            foreach (var t in CoordinateStationaryParameters(freeSpan.Hull.Curve, lineNormal))
            {
                var freeRange = new ParameterInterval(t);
                AddContact(a, b, firstFixed ? fixedRange : freeRange, firstFixed ? freeRange : fixedRange);
            }
        }

        private void SearchInterior(IntersectionSpan a, IntersectionSpan b, bool? reversedTrace)
        {
            var pending = new Stack<(IntersectionHull First, IntersectionHull Second)>();
            pending.Push((a.Hull, b.Hull));
            var local = new LocalSolverNd(Evaluate, new([UnitInterval, UnitInterval]), new()
            {
                DesiredAccuracy = 1e-27, MaximumIterations = 32, StepCuttingEnabled = true,
                BoundaryPolicy = LocalSystemBoundaryPolicy.Ignore,
            });
            Span<double> parameters = stackalloc double[2];
            while (pending.TryPop(out var box))
            {
                if (--_remaining < 0)
                    throw new ArithmeticException("The projected bitangent search exceeded the subdivision budget.");
                var (x, y) = box;
                if (!MayHaveDistinctPositions(x, y) || HaveTransverseCones(x, y) ||
                    !MayShareTangentLine(x, y) || !MayShareTangentLine(y, x))
                    continue;
                if (reversedTrace is { } reverse && TangentOrderExcludesPair(a.Hull.Curve, x.Domain, y.Domain, reverse))
                    continue;

                if (x.Domain.Length <= RootWidth && y.Domain.Length <= RootWidth)
                {
                    var result = local.Solve([x.Domain.Evaluate(.5), y.Domain.Evaluate(.5)], Roundoff, parameters);
                    if (result.HasSolution && x.Domain.Contains(parameters[0], Roundoff) && y.Domain.Contains(parameters[1], Roundoff))
                        AddContact(a, b, new(SnapUnit(parameters[0])), new(SnapUnit(parameters[1])));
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

            bool Evaluate(ReadOnlySpan<double> t, Span<double> values, DenseMatrix? jacobian, ParameterDomain? domain,
                out LocalSystemEvaluation evaluation)
            {
                evaluation = default;
                var p = ReadJet(a.Hull.Curve, t[0]);
                var q = ReadJet(b.Hull.Curve, t[1]);
                if (!p.FirstDerivative.TryNormalizeDirection(out var dp) || !q.FirstDerivative.TryNormalizeDirection(out var dq))
                    return false;
                var connector = q.Position.OffsetFrom(p.Position);
                values[0] = Det(dp, dq);
                values[1] = Det(dp, connector);
                if (jacobian is not null)
                {
                    var ddp = p.SecondDerivative.Subtract(dp.Scale(p.SecondDerivative.Dot(dp))).Divide(p.FirstDerivative.Length);
                    var ddq = q.SecondDerivative.Subtract(dq.Scale(q.SecondDerivative.Dot(dq))).Divide(q.FirstDerivative.Length);
                    jacobian[0, 0] = Det(ddp, dq);
                    jacobian[0, 1] = Det(dp, ddq);
                    jacobian[1, 0] = Det(ddp, connector);
                    jacobian[1, 1] = Det(dp, q.FirstDerivative);
                }
                return true;
            }
        }

        private bool MayHaveDistinctPositions(IntersectionHull a, IntersectionHull b)
        {
            var low = a.Bounds.Min.OffsetFrom(b.Bounds.Max);
            var high = a.Bounds.Max.OffsetFrom(b.Bounds.Min);
            var extreme = new Vector3d(Math.Max(Math.Abs(low.X), Math.Abs(high.X)),
                Math.Max(Math.Abs(low.Y), Math.Abs(high.Y)), Math.Max(Math.Abs(low.Z), Math.Abs(high.Z)));
            return extreme.Length > _minimumGap;
        }

        private bool MayShareTangentLine(IntersectionHull a, IntersectionHull b)
        {
            var low = b.Bounds.Min.OffsetFrom(a.Bounds.Max);
            var high = b.Bounds.Max.OffsetFrom(a.Bounds.Min);
            var negative = false;
            var positive = false;
            var points = a.Curve.ControlPoints;
            // Positive rational weights place the tangent in the cone of ordered control edges.
            for (var i = 1; i < points.Length; i++)
            {
                if (!points[i].OffsetFrom(points[i - 1]).TryNormalizeDirection(out var edge))
                    continue;
                var axis = new Vector3d(-edge.Y, edge.X, 0);
                negative |= Extreme(axis, low, high) <= Roundoff;
                positive |= Extreme(axis, high, low) >= -Roundoff;
                if (negative && positive)
                    return true;
            }
            return !negative && !positive;

            static double Extreme(Vector3d axis, Vector3d a, Vector3d b) => axis.X * (axis.X >= 0 ? a.X : b.X) +
                axis.Y * (axis.Y >= 0 ? a.Y : b.Y) + axis.Z * (axis.Z >= 0 ? a.Z : b.Z);
        }

        private bool TangentOrderExcludesPair(BSplineCurve source, ParameterInterval x, ParameterInterval y, bool reversed)
        {
            if (reversed)
                y = new(1 - y.Max, 1 - y.Min);
            var hull = new ParameterInterval(Math.Min(x.Min, y.Min), Math.Max(x.Max, y.Max));
            return hull.Length <= .5 && x.TryIntersect(y, out _) && HasStrictlyOrderedTangents(source.Extract(hull));
        }

        private bool HasStrictlyOrderedTangents(BSplineCurve bezier)
        {
            var weights = ScaleDirectedWeights(bezier.Weights, bezier.ControlPoints.Length);
            var controls = new Vector3d[bezier.ControlPoints.Length];
            var edges = new Vector3d[bezier.Degree];
            for (var i = 0; i < controls.Length; i++)
                controls[i] = bezier.ControlPoints[i].OffsetFrom(bezier.ControlPoints[0]).Scale(weights[i]);
            for (var i = 0; i < edges.Length; i++)
                edges[i] = controls[i + 1].Subtract(controls[i]);
            var velocity = bezier.Weights.IsEmpty ? edges : RationalVelocity(controls, weights, edges, new double[controls.Length]);
            var direction = new List<Vector3d>(velocity.Length);
            foreach (var vector in velocity)
                if (vector.TryNormalizeDirection(out var unit))
                    direction.Add(unit);
            if (direction.Count < 2 || direction.Any(unit => unit.Dot(direction[0]) <= 0))
                return false;
            var positive = false;
            var negative = false;
            for (var i = 0; i < direction.Count - 1; i++)
                for (var j = i + 1; j < direction.Count; j++)
                {
                    var cross = Det(direction[i], direction[j]);
                    positive |= cross > 0;
                    negative |= cross < 0;
                    if (positive && negative)
                        return false;
                }
            // Ordered Bernstein coefficients in one half-plane give a strictly monotone tangent angle.
            return positive || negative;
        }

        private void AddContact(IntersectionSpan a, IntersectionSpan b, ParameterInterval u, ParameterInterval v)
        {
            var bestGap = _minimumGap;
            var bestU = 0d;
            var bestV = 0d;
            var bestTangentA = default(Vector3d);
            var bestTangentB = default(Vector3d);
            ReadOnlySpan<double> firstParameters = u.Length == 0 ? [u.Min] : [u.Min, u.Max];
            ReadOnlySpan<double> secondParameters = v.Length == 0 ? [v.Min] : [v.Min, v.Max];
            foreach (var t in firstParameters)
                foreach (var s in secondParameters)
                {
                    var connector = b.Hull.Curve.Evaluate(s).OffsetFrom(a.Hull.Curve.Evaluate(t));
                    var gap = connector.Length;
                    if (gap <= bestGap || !TryTangent(a, t, out var ta) || !TryTangent(b, s, out var tb))
                        continue;
                    var residual = Math.Max(Math.Abs(Det(ta, connector)), Math.Abs(Det(tb, connector)));
                    if (Math.Abs(Det(ta, tb)) > Roundoff || residual > Roundoff)
                        continue;
                    (bestGap, bestU, bestV, bestTangentA, bestTangentB) = (gap, t, s, ta, tb);
                }
            if (!(bestGap > _minimumGap))
                return;
            var witness = ReadCurvePairWitness(first, second, a, b, bestU, bestV);
            var rotated = _metric.Between(witness.SecondPoint, witness.FirstPoint);
            var projected = normal.Cross(rotated);
            if (!projected.TryNormalizeDirection(out var direction) || projected.Length <= distanceTolerance)
                return;
            var displacement = _frame.ToPlane(rotated);
            var scale = displacement.MaximumMagnitude;
            var scaledGap = displacement.Divide(scale);
            var worldResidual = Math.Max(Math.Abs(Det(bestTangentA, scaledGap)), Math.Abs(Det(bestTangentB, scaledGap))) * scale;
            if (!double.IsFinite(worldResidual))
                throw new ArithmeticException("The projected bitangent residual exceeds the finite range.");
            var contact = new ProjectedBitangent(new(a.Domain.Evaluate(u.Min), a.Domain.Evaluate(u.Max)),
                new(b.Domain.Evaluate(v.Min), b.Domain.Evaluate(v.Max)), witness, direction, worldResidual);
            for (var i = 0; i < _contacts.Count; i++)
            {
                var previous = _contacts[i];
                if (!contact.FirstParameters.HasSameBounds(previous.FirstParameters.Min, previous.FirstParameters.Max, _uResolution) ||
                    !contact.SecondParameters.HasSameBounds(previous.SecondParameters.Min, previous.SecondParameters.Max, _vResolution) ||
                    !SameLine(contact, previous))
                    continue;
                if (contact.Residual < previous.Residual)
                    _contacts[i] = contact;
                return;
            }
            _contacts.Add(contact);
        }

        private bool SameLine(ProjectedBitangent a, ProjectedBitangent b)
        {
            var ax = _frame.ToPlane(_metric.Measure(a.Direction));
            var bx = _frame.ToPlane(_metric.Measure(b.Direction));
            return Math.Abs(Det(ax, bx)) <= 8 * Roundoff &&
                Math.Abs(Det(ax, _frame.ToPlane(_metric.Between(a.Witness.FirstPoint, b.Witness.FirstPoint).Divide(_scale)))) <= Roundoff &&
                SameSide(first, a.Witness.FirstParameter, a.Witness.FirstSide, b.Witness.FirstSide) &&
                SameSide(second, a.Witness.SecondParameter, a.Witness.SecondSide, b.Witness.SecondSide);

            static bool SameSide(BSplineCurve curve, double value, SplineKnotSide a, SplineKnotSide b) =>
                a == b || !curve.HasPointQueryBreak(value);
        }

        private static bool TryTangent(IntersectionSpan span, double t, out Vector3d tangent)
        {
            var curve = span.IsPoint ? span.Source : span.Hull.Curve;
            var parameter = span.IsPoint ? span.Domain.Min : t;
            var side = span.Side(t);
            var (_, firstDerivative) = curve.EvaluateWithDerivative(parameter, side);
            if ((span.IsPoint || firstDerivative.Length > Roundoff * span.Hull.Bounds.MaximumLength) &&
                firstDerivative.TryNormalizeDirection(out tangent))
                return true;
            Span<Vector3d> derivatives = curve.Degree <= 32 ? stackalloc Vector3d[curve.Degree] : new Vector3d[curve.Degree];
            tangent = default;
            for (var order = 2; order <= curve.Degree; order++)
            {
                curve.EvaluateDerivatives(parameter, derivatives[..order], side);
                if (derivatives[order - 1].TryNormalizeDirection(out tangent))
                    return true;
            }
            return false;
        }

        private static CurveDerivatives3d ReadJet(BSplineCurve curve, double t)
        {
            Span<Vector3d> derivatives = stackalloc Vector3d[2];
            t = Math.Clamp(t, 0, 1);
            var point = curve.EvaluateDerivatives(t, derivatives, t == 1 ? SplineKnotSide.Left : SplineKnotSide.Right);
            return new(point, derivatives[0], derivatives[1]);
        }

        private static double Det(Vector3d a, Vector3d b) => a.X * b.Y - a.Y * b.X;

        private static double SnapUnit(double value) => value <= Roundoff ? 0 : value >= 1 - Roundoff ? 1 : value;
    }
}
