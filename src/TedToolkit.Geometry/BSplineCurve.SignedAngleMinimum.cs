// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_SIGNED_ANGLE_MINIMIZE and sm_SolveMinSignedAngle in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A bounded contact with a minimum signed connector angle in an orthogonal projection.</summary>
/// <param name="FirstParameters">The point or interval of contact on the first spline.</param>
/// <param name="SecondParameters">The point or interval of contact on the second spline.</param>
/// <param name="Witness">A pair of original spatial points whose projected connector realizes the angle.</param>
/// <param name="Angle">The signed angle in radians from the reference direction to the first-to-second connector.</param>
public readonly record struct CurvePairAngleMinimum(ParameterInterval FirstParameters, ParameterInterval SecondParameters,
    CurvePairWitness Witness, double Angle)
{
    /// <summary>Gets whether at least one contact parameter varies over an interval.</summary>
    public bool IsRange => FirstParameters.Length > 0 || SecondParameters.Length > 0;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds the minimum signed projected connector angle among bounded endpoints, corners, and tangent contacts.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">An orthogonal projection plane whose normal orients positive rotation.</param>
    /// <param name="referenceDirection">A finite direction with a nonzero in-plane component that defines zero angle.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <param name="angleTolerance">The finite nonnegative allowance in radians above the minimum angle.</param>
    /// <param name="singleResult">Whether to keep the best result, breaking exact angular ties by the witness parameters.</param>
    /// <returns>Contact pairs in ascending angle and witness-parameter order.</returns>
    /// <remarks>The connector points from this spline to the other spline. Angles are in the interval (-π, π].
    /// The candidates comprise pairs of endpoints or corners, single tangencies through an endpoint or corner,
    /// and common tangencies. For a range, parameter pairs must have a nonzero projected connector in the
    /// reported direction. Zero-length projected connectors have no angle.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection or reference direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or the angular tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairAngleMinimum[] FindSignedAngleMinima(BSplineCurve other, PlaneProjection3d projection,
        Vector3d referenceDirection, ParameterInterval? interval = null, ParameterInterval? otherInterval = null,
        double angleTolerance = 0, bool singleResult = false)
    {
        ArgumentNullException.ThrowIfNull(other);
        var domainA = ValidatePairInterval(this, interval, nameof(interval));
        var domainB = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        if (!(angleTolerance >= 0 && double.IsFinite(angleTolerance)))
            throw new ArgumentOutOfRangeException(nameof(angleTolerance));
        var normal = GetPointQueryNormal(projection);
        var metric = new PointQueryMetric(default, normal);
        var frame = ProjectionCoordinates.Create(normal);
        if (!referenceDirection.TryNormalizeDirection(out var unit) ||
            !frame.ToPlane(metric.Measure(unit)).TryNormalizeDirection(out var reference))
            throw new ArgumentException("The reference direction must have a nonzero in-plane component.", nameof(referenceDirection));
        var (a, b, _) = ProjectCurvePair(this, other, Evaluate(domainA.Min), metric, frame);
        return new SignedAngleSearch(this, other, reference, domainA, domainB).Run(a, b, angleTolerance, singleResult);
    }

    private sealed class SignedAngleSearch(BSplineCurve first, BSplineCurve second, Vector3d reference,
        ParameterInterval domainA, ParameterInterval domainB)
    {
        private const double Roundoff = 128 * PointQueryRoundoff;
        private const double AngleRoundoff = 4 * Roundoff;
        private static readonly Vector3d Normal = new(0, 0, 1);
        private static readonly ParameterInterval UnitInterval = new(0, 1);
        private readonly double _uResolution = 2048 * PointQueryRoundoff * domainA.Length;
        private readonly double _vResolution = 2048 * PointQueryRoundoff * domainB.Length;
        private readonly List<CurvePairAngleMinimum> _candidates = [];

        public CurvePairAngleMinimum[] Run(BSplineCurve a, BSplineCurve b, double angleTolerance, bool singleResult)
        {
            var x = GetProjectedPairSpans(a, domainA, partitionLinearTurns: true)
                .Select(span => (Span: span, Boundaries: Boundaries(span))).ToArray();
            var y = GetProjectedPairSpans(b, domainB, partitionLinearTurns: true)
                .Select(span => (Span: span, Boundaries: Boundaries(span))).ToArray();
            foreach (var left in x)
            foreach (var right in y)
            {
                foreach (var u in left.Boundaries)
                {
                    foreach (var v in right.Boundaries)
                        AddLocal(left.Span, right.Span, u, v);
                    SearchFromBoundary(left.Span, right.Span, u, firstFixed: true);
                }
                foreach (var v in right.Boundaries)
                    SearchFromBoundary(left.Span, right.Span, v, firstFixed: false);
            }
            foreach (var hit in new ProjectedBitangentSearch(a, b, Normal, 0).Run(domainA, domainB))
            {
                if (hit.IsRange)
                {
                    foreach (var (u, sideA) in Ends(hit.FirstParameters, hit.Witness.FirstSide))
                    foreach (var (v, sideB) in Ends(hit.SecondParameters, hit.Witness.SecondSide))
                        Add(hit.FirstParameters, hit.SecondParameters, u, v, sideA, sideB,
                            b.Evaluate(v, sideB).OffsetFrom(a.Evaluate(u, sideA)));
                }
                else
                    Add(hit.FirstParameters, hit.SecondParameters, hit.Witness.FirstParameter, hit.Witness.SecondParameter,
                        hit.Witness.FirstSide, hit.Witness.SecondSide, hit.Witness.SecondPoint.OffsetFrom(hit.Witness.FirstPoint));
            }

            if (_candidates.Count == 0)
                return [];
            var best = _candidates.Min(hit => hit.Angle);
            var results = _candidates.Where(hit => hit.Angle <= best + angleTolerance + AngleRoundoff).ToArray();
            var distinct = results.Where(hit => !results.Any(range => range.IsRange && !SameIntervals(range, hit) &&
                    hit.FirstParameters.IsContainedBy(range.FirstParameters, _uResolution) &&
                    hit.SecondParameters.IsContainedBy(range.SecondParameters, _vResolution) && Covers(range, hit)))
                .OrderBy(hit => hit.Angle).ThenBy(hit => hit.Witness.FirstParameter).ThenBy(hit => hit.Witness.SecondParameter).ToArray();
            return singleResult && distinct.Length > 1 ? [distinct[0]] : distinct;
        }

        private static ParameterInterval[] Boundaries(IntersectionSpan span)
        {
            if (span.IsPoint)
                return [new(0)];
            if (span.IsConstantRange)
                return [UnitInterval];
            var boundaries = new List<ParameterInterval>();
            if (IsBoundary(0))
                boundaries.Add(new(0));
            if (IsBoundary(1))
                boundaries.Add(new(1));
            var direction = span.Hull.Bounds.Size.X >= span.Hull.Bounds.Size.Y ? new Vector3d(1, 0, 0) : new Vector3d(0, 1, 0);
            foreach (var t in CoordinateStationaryParameters(span.Hull.Curve, direction))
                if (t is > 0 and < 1 && span.Hull.Curve.EvaluateWithDerivative(t).Derivative.Length <=
                    Roundoff * span.Hull.Bounds.MaximumLength && IsStationaryCorner(span.Hull.Curve, t))
                    boundaries.Add(new(t));
            return boundaries.ToArray();

            bool IsBoundary(double parameter)
            {
                if (span.Across(parameter) is not { } adjacent)
                    return true;
                if (span.Hull.Curve.Evaluate(parameter).OffsetFrom(adjacent.Hull.Curve.Evaluate(1 - parameter)).Length > Roundoff)
                    return true;
                return !TryInwardTangent(span, parameter, out var tangent) ||
                    !TryInwardTangent(adjacent, 1 - parameter, out var continuation) ||
                    tangent.Dot(continuation) > 0 || tangent.Cross(continuation).Length > Roundoff;
            }
        }

        private static bool IsStationaryCorner(BSplineCurve curve, double t)
        {
            var metric = new PointQueryMetric(default, Normal);
            return !curve.TryLimitingProjectedDirection(t, SplineKnotSide.Left, metric, out var before) ||
                !curve.TryLimitingProjectedDirection(t, SplineKnotSide.Right, metric, out var after) ||
                before.Dot(after) < 0 || before.Cross(after).Length > Roundoff;
        }

        private static bool TryInwardTangent(IntersectionSpan span, double parameter, out Vector3d direction)
        {
            var controls = span.Hull.Curve.ControlPoints;
            var point = parameter == 0 ? controls[0] : controls[^1];
            for (var i = 1; i < controls.Length; i++)
            {
                var next = parameter == 0 ? controls[i] : controls[^(1 + i)];
                if (next.OffsetFrom(point).TryNormalizeDirection(out direction))
                    return true;
            }
            direction = default;
            return false;
        }

        private void SearchFromBoundary(IntersectionSpan a, IntersectionSpan b, ParameterInterval boundary, bool firstFixed)
        {
            var fixedSpan = firstFixed ? a : b;
            var freeSpan = firstFixed ? b : a;
            if (freeSpan.IsPoint || freeSpan.IsConstantRange)
                return;
            var point = fixedSpan.Hull.Curve.Evaluate(boundary.Min);
            var curve = freeSpan.Hull.Curve;
            var metric = new PointQueryMetric(point, Normal);
            var polynomial = BuildPointQueryPolynomial(curve.ControlPoints, curve.Weights, metric, projectedTangent: true);
            if (polynomial.IsFlat)
            {
                AddFree(UnitInterval);
                return;
            }
            if (Math.Abs(polynomial.Coefficients[0]) <= polynomial.Zero)
                CheckTangent(0);
            foreach (var parameter in IsolateBernsteinRoots(polynomial.Coefficients, polynomial.Zero))
                CheckTangent(parameter);
            if (Math.Abs(polynomial.Coefficients[^1]) <= polynomial.Zero)
                CheckTangent(1);

            void CheckTangent(double parameter)
            {
                if (curve.TryProjectedTangentAt(parameter, freeSpan.Side(parameter), metric, Roundoff, out _))
                    AddFree(new(parameter));
            }

            void AddFree(ParameterInterval contact)
            {
                if (firstFixed)
                    AddLocal(a, b, boundary, contact);
                else
                    AddLocal(a, b, contact, boundary);
            }
        }

        private void AddLocal(IntersectionSpan a, IntersectionSpan b, ParameterInterval left, ParameterInterval right)
        {
            var firstParameters = new ParameterInterval(a.Domain.Evaluate(left.Min), a.Domain.Evaluate(left.Max));
            var secondParameters = new ParameterInterval(b.Domain.Evaluate(right.Min), b.Domain.Evaluate(right.Max));
            foreach (var u in left.Length == 0 ? new[] { left.Min } : [left.Min, left.Max])
            foreach (var v in right.Length == 0 ? new[] { right.Min } : [right.Min, right.Max])
                Add(firstParameters, secondParameters, a.Domain.Evaluate(u), b.Domain.Evaluate(v), a.Side(u), b.Side(v),
                    b.Hull.Curve.Evaluate(v).OffsetFrom(a.Hull.Curve.Evaluate(u)));
        }

        private void Add(ParameterInterval intervalA, ParameterInterval intervalB, double u, double v,
            SplineKnotSide sideA, SplineKnotSide sideB, Vector3d connector)
        {
            if (connector.Length <= Roundoff)
                return;
            var cross = reference.X * connector.Y - reference.Y * connector.X;
            var dot = reference.Dot(connector);
            var angle = dot < 0 && Math.Abs(cross) <= Roundoff * -dot ? Math.PI : Math.Atan2(cross, dot);
            var witness = new CurvePairWitness(u, v, sideA, sideB, first.Evaluate(u, sideA), second.Evaluate(v, sideB));
            var candidate = new CurvePairAngleMinimum(intervalA, intervalB, witness, angle);
            if (!_candidates.Any(previous => SameIntervals(previous, candidate) && Covers(previous, candidate)))
                _candidates.Add(candidate);
        }

        private bool SameIntervals(CurvePairAngleMinimum a, CurvePairAngleMinimum b) =>
            Math.Abs(a.FirstParameters.Min - b.FirstParameters.Min) <= _uResolution &&
            Math.Abs(a.FirstParameters.Max - b.FirstParameters.Max) <= _uResolution &&
            Math.Abs(a.SecondParameters.Min - b.SecondParameters.Min) <= _vResolution &&
            Math.Abs(a.SecondParameters.Max - b.SecondParameters.Max) <= _vResolution;

        private bool Covers(CurvePairAngleMinimum range, CurvePairAngleMinimum point) =>
            Math.Abs(range.Angle - point.Angle) <= AngleRoundoff &&
            Contains(range.FirstParameters, range.Witness.FirstSide, point.Witness.FirstParameter, point.Witness.FirstSide, first, _uResolution) &&
            Contains(range.SecondParameters, range.Witness.SecondSide, point.Witness.SecondParameter, point.Witness.SecondSide, second, _vResolution);

        private static bool Contains(ParameterInterval range, SplineKnotSide rangeSide, double value, SplineKnotSide side,
            BSplineCurve curve, double tolerance)
        {
            if (!range.Contains(value, tolerance))
                return false;
            if (!curve.HasPointQueryBreak(value))
                return true;
            if (range.Length == 0)
                return side == rangeSide;
            return value == range.Min ? side == SplineKnotSide.Right :
                value == range.Max ? side == SplineKnotSide.Left : range.Contains(value);
        }

        private static IEnumerable<(double Parameter, SplineKnotSide Side)> Ends(ParameterInterval interval, SplineKnotSide side)
        {
            if (interval.Length == 0)
            {
                yield return (interval.Min, side);
                yield break;
            }
            yield return (interval.Min, SplineKnotSide.Right);
            yield return (interval.Max, SplineKnotSide.Left);
        }
    }
}
