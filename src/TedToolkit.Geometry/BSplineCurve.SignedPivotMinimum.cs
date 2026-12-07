// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_SIGNED_PIVOT_MINIMIZE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A pair or continuous family that minimizes signed rotation about a projected pivot.</summary>
/// <param name="Start">The isolated solution or the first pair of a range.</param>
/// <param name="End">The final pair of a range. The second parameter can decrease.</param>
/// <param name="Angle">The signed first-to-second rotation in radians in the interval [-π, π).</param>
/// <param name="HasIndependentParameters">Whether both parameters can vary independently within the range.</param>
public readonly record struct CurvePairPivotMinimum(CurvePairWitness Start, CurvePairWitness End, double Angle,
    bool HasIndependentParameters = false)
{
    /// <summary>Gets whether either solution parameter spans a range.</summary>
    public bool IsRange => Start.FirstParameter != End.FirstParameter || Start.SecondParameter != End.SecondParameter;
}

public sealed partial class BSplineCurve
{
    /// <summary>Minimizes signed rotation from the first projected spline to the second at equal projected radii.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">An orthogonal projection plane whose origin is the pivot and whose normal orients positive rotation.</param>
    /// <param name="sideDirection">A finite direction with a nonzero in-plane component. It selects a closed half-plane for the second spline.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the other spline, or null for its natural domain.</param>
    /// <param name="angleTolerance">A finite nonnegative tie allowance in radians above the smallest angle.</param>
    /// <param name="singleResult">Whether to keep only the best solution, breaking exact ties by the start parameters.</param>
    /// <returns>Point pairs and ranges ordered by signed angle and then by their start parameters.</returns>
    /// <remarks>Zero projected radius has no rotation angle. Each witness retains its original spatial point and knot side.
    /// A range's endpoint pairs bound its angular correspondence or its matching radial intervals.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection or side direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or the tie allowance is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairPivotMinimum[] FindSignedPivotMinima(BSplineCurve other, PlaneProjection3d projection, Vector3d sideDirection,
        ParameterInterval? interval = null, ParameterInterval? otherInterval = null, double angleTolerance = 0,
        bool singleResult = false)
    {
        ArgumentNullException.ThrowIfNull(other);
        var firstDomain = ValidatePairInterval(this, interval, nameof(interval));
        var secondDomain = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        var normal = GetPointQueryNormal(projection);
        if (!(angleTolerance >= 0 && double.IsFinite(angleTolerance)))
            throw new ArgumentOutOfRangeException(nameof(angleTolerance));
        var metric = new PointQueryMetric(projection.Origin, normal);
        var frame = ProjectionCoordinates.Create(normal);
        if (!sideDirection.TryNormalizeDirection(out var unit) ||
            !frame.ToPlane(metric.Measure(unit)).TryNormalizeDirection(out var side))
            throw new ArgumentException("The side direction must have a nonzero component in the projection plane.", nameof(sideDirection));
        var (a, b, _) = ProjectCurvePair(this, other, projection.Origin, metric, frame);
        return new SignedPivotSearch(this, other, side, angleTolerance).Run(a, b, firstDomain, secondDomain, singleResult);
    }

    private sealed partial class SignedPivotSearch(BSplineCurve first, BSplineCurve second, Vector3d side, double angleTolerance)
    {
        private const double Roundoff = 64 * PointQueryRoundoff;
        private const double MinimumRadius = 8 * Roundoff;
        private readonly List<CurvePairPivotMinimum> _candidates = [];
        private double _firstResolution;
        private double _secondResolution;

        public CurvePairPivotMinimum[] Run(BSplineCurve a, BSplineCurve b, ParameterInterval firstDomain,
            ParameterInterval secondDomain, bool singleResult)
        {
            _firstResolution = 512 * PointQueryRoundoff * firstDomain.Length;
            _secondResolution = 512 * PointQueryRoundoff * secondDomain.Length;
            var left = GetProjectedPairSpans(a, firstDomain, partitionLinearTurns: true)
                .SelectMany(span => SplitByRadius(span, span.Hull.Domain)).ToArray();
            var right = GetProjectedPairSpans(b, secondDomain, partitionLinearTurns: true)
                .SelectMany(span => VisibleIntervals(span).SelectMany(domain => SplitByRadius(span, domain))).ToArray();
            foreach (var x in left)
            foreach (var y in right)
                Search(x, y);
            if (_candidates.Count == 0)
                return [];
            var limit = _candidates.Min(hit => hit.Angle) + angleTolerance + Roundoff;
            var results = _candidates.Where(hit => hit.Angle <= limit)
                .OrderBy(hit => hit.Angle).ThenBy(hit => hit.Start.FirstParameter).ThenBy(hit => hit.Start.SecondParameter).ToArray();
            var distinct = results.Where(hit => hit.IsRange || !results.Any(range => range.IsRange &&
                (SameWitness(hit.Start, range.Start) || SameWitness(hit.Start, range.End)))).ToArray();
            return singleResult && distinct.Length > 1 ? [distinct[0]] : distinct;
        }

        private IEnumerable<ParameterInterval> VisibleIntervals(IntersectionSpan span)
        {
            var plane = new Plane3d(default, side);
            var curve = span.Hull.Curve;
            var visible = curve.ClassifyAgainstPlane(plane, span.Hull.Domain, Roundoff)
                .Where(region => region.Side != CurvePlaneSide.Negative).Select(region => region.Parameters).ToArray();
            foreach (var interval in visible)
                yield return interval;
            foreach (var hit in curve.IntersectPlane(plane, span.Hull.Domain, Roundoff))
                if (!hit.IsRange && !visible.Any(interval => interval.Contains(hit.Parameters.Min, Roundoff)))
                    yield return hit.Parameters;
        }

        private static IEnumerable<RadialBranch> SplitByRadius(IntersectionSpan span, ParameterInterval local)
        {
            var curve = Crop(span.Hull.Curve, local);
            if (BuildPointQueryPolynomial(curve.ControlPoints, curve.Weights, new(default)).IsFlat)
            {
                yield return new RadialBranch(span, local, curve, fixedRadius: true);
                yield break;
            }
            var cuts = curve.SolvePointInSpans(default(Point3d), new(CurvePointQuery.Normal), new(0, 1))
                .Select(hit => hit.Parameters.Min).Where(t => t > 0 && t < 1).Append(1).Distinct().Order().ToArray();
            var start = 0d;
            foreach (var end in cuts)
            {
                var section = new ParameterInterval(local.Evaluate(start), local.Evaluate(end));
                yield return new RadialBranch(span, section, Crop(span.Hull.Curve, section), fixedRadius: false);
                start = end;
            }
        }

        private static BSplineCurve Crop(BSplineCurve curve, ParameterInterval interval)
        {
            if (interval.Length > 0)
                return interval.Min == 0 && interval.Max == 1 ? curve : curve.Extract(interval).Reparameterize(new(0, 1));
            var point = curve.Evaluate(interval.Min);
            return new(1, [point, point], [0, 0, 1, 1]);
        }

        private void Search(RadialBranch a, RadialBranch b)
        {
            var low = Math.Max(MinimumRadius, Math.Max(a.MinimumRadius, b.MinimumRadius));
            var high = Math.Min(a.MaximumRadius, b.MaximumRadius);
            if (high < MinimumRadius || low > high + Roundoff)
                return;
            if (SearchOpposition(a, b) && angleTolerance == 0)
                return;
            if (a.FixedRadius || b.FixedRadius)
            {
                SearchFixedRadius(a, b);
                return;
            }
            if (high <= low)
            {
                var radius = Math.Min(low, high);
                var u = a.AtRadius(radius);
                var v = b.AtRadius(radius);
                Add(a, b, u, v, u, v);
                return;
            }
            if (SearchRotatedTrace(a, b, low, high))
                return;
            SearchAngularExtrema(a, b, low, high);
        }

        private void SearchFixedRadius(RadialBranch a, RadialBranch b)
        {
            var radius = a.FixedRadius ? a.MinimumRadius : b.MinimumRadius;
            var choicesA = a.FixedRadius ? AngleContacts(a) : [new(a.AtRadius(radius))];
            var choicesB = b.FixedRadius ? AngleContacts(b) : [new(b.AtRadius(radius))];
            foreach (var x in choicesA)
            foreach (var y in choicesB)
                Add(a, b, x.Min, y.Min, x.Max, y.Max, independent: x.Length > 0 && y.Length > 0);
        }

        private static ParameterInterval[] AngleContacts(RadialBranch branch)
        {
            if (branch.Bounds.Min == branch.Bounds.Max)
                return [new(0, 1)];
            var parameters = CoordinateStationaryParameters(branch.Curve, new(1, 0, 0));
            parameters.UnionWith(CoordinateStationaryParameters(branch.Curve, new(0, 1, 0)));
            return parameters.Select(value => new ParameterInterval(value)).ToArray();
        }

        private bool SearchOpposition(RadialBranch a, RadialBranch b)
        {
            var reflectedBounds = new Bounds3d(b.Bounds.Max.OffsetFrom(default).Scale(-1).AsPoint(),
                b.Bounds.Min.OffsetFrom(default).Scale(-1).AsPoint());
            if (a.Bounds.MinimumDistanceTo(reflectedBounds) > Roundoff)
                return false;
            var reflected = Rotate(b.Curve, -1, 0);
            var contacts = a.Curve.IntersectCurve(reflected, Roundoff);
            var found = false;
            foreach (var hit in contacts.Points)
            {
                var u0 = a.Bounds.Min == a.Bounds.Max ? 0 : hit.FirstParameter;
                var u1 = a.Bounds.Min == a.Bounds.Max ? 1 : hit.FirstParameter;
                var v0 = b.Bounds.Min == b.Bounds.Max ? 0 : hit.SecondParameter;
                var v1 = b.Bounds.Min == b.Bounds.Max ? 1 : hit.SecondParameter;
                found |= Add(a, b, u0, v0, u1, v1, independent: u0 != u1 && v0 != v1, requireOpposition: true);
            }
            foreach (var range in contacts.LinearOverlaps.Concat(contacts.CurvedOverlaps))
                found |= Add(a, b, range.FirstParameters.Min, range.SecondStartParameter,
                    range.FirstParameters.Max, range.SecondEndParameter, requireOpposition: true);
            return found;
        }

        private bool SearchRotatedTrace(RadialBranch a, RadialBranch b, double low, double high)
        {
            var u0 = a.AtRadius(low);
            var u1 = a.AtRadius(high);
            var v0 = b.AtRadius(low);
            var v1 = b.AtRadius(high);
            if (u0 == u1 || v0 == v1)
                return false;
            var startAngle = Angle(a.Curve.Evaluate(u0), b.Curve.Evaluate(v0));
            var endAngle = Angle(a.Curve.Evaluate(u1), b.Curve.Evaluate(v1));
            if (Math.Abs(startAngle - endAngle) > Roundoff)
                return false;
            var center = low + (high - low) / 2;
            var midAngle = Angle(a.Curve.Evaluate(a.AtRadius(center)), b.Curve.Evaluate(b.AtRadius(center)));
            if (Math.Abs(startAngle - midAngle) > Roundoff)
                return false;
            var x = Crop(a.Curve, new(u0, u1));
            var y = Crop(b.Curve, new(v0, v1));
            if (a.Increasing != b.Increasing)
                y = y.Reverse();
            var (sin, cos) = Math.SinCos(startAngle);
            return VerifyCurveCoincidence(Rotate(x, cos, sin), y, Roundoff, Roundoff, out _) &&
                Add(a, b, u0, v0, u1, v1);
        }

        private static BSplineCurve Rotate(BSplineCurve curve, double cos, double sin)
        {
            var controls = curve.ControlPoints.ToArray();
            for (var i = 0; i < controls.Length; i++)
            {
                var p = controls[i];
                controls[i] = new(cos * p.X - sin * p.Y, sin * p.X + cos * p.Y, 0);
            }
            return FromControlNet(curve.Degree, controls, curve.Knots, curve.Weights);
        }

        private bool Add(RadialBranch a, RadialBranch b, double u, double v, double endU, double endV, bool independent = false,
            bool requireOpposition = false)
        {
            if (u > endU)
                (u, v, endU, endV) = (endU, endV, u, v);
            var p = a.Curve.Evaluate(u);
            var q = b.Curve.Evaluate(v);
            var endP = a.Curve.Evaluate(endU);
            var endQ = b.Curve.Evaluate(endV);
            if (!IsFeasible(p, q) || !IsFeasible(endP, endQ))
                return false;
            var angle = Angle(p, q);
            if (requireOpposition && (angle != -Math.PI || Angle(endP, endQ) != -Math.PI))
                return false;
            var start = ReadCurvePairWitness(first, second, a.Span, b.Span, a.Local.Evaluate(u), b.Local.Evaluate(v));
            var end = ReadCurvePairWitness(first, second, a.Span, b.Span, a.Local.Evaluate(endU), b.Local.Evaluate(endV));
            if (!_candidates.Any(hit => SameWitness(hit.Start, start) && SameWitness(hit.End, end)))
                _candidates.Add(new(start, end, angle, independent && start.FirstParameter != end.FirstParameter &&
                    start.SecondParameter != end.SecondParameter));
            return true;
        }

        private bool IsFeasible(Point3d p, Point3d q)
        {
            var radius1 = Radius(p);
            var radius2 = Radius(q);
            return radius1 >= MinimumRadius / 2 && radius2 >= MinimumRadius / 2 &&
                Math.Abs(radius1 - radius2) <= Roundoff && q.OffsetFrom(default).Dot(side) >= -Roundoff;
        }

        private static double Angle(Point3d p, Point3d q)
        {
            var cross = p.X * q.Y - p.Y * q.X;
            var dot = p.X * q.X + p.Y * q.Y;
            return dot < 0 && Math.Abs(cross) <= Roundoff * -dot ? -Math.PI : Math.Atan2(cross, dot);
        }

        private static double Radius(Point3d p) => double.Hypot(p.X, p.Y);

        private bool SameWitness(CurvePairWitness a, CurvePairWitness b) =>
            Math.Abs(a.FirstParameter - b.FirstParameter) <= _firstResolution &&
            Math.Abs(a.SecondParameter - b.SecondParameter) <= _secondResolution &&
            (a.FirstSide == b.FirstSide || !first.HasPointQueryBreak(a.FirstParameter)) &&
            (a.SecondSide == b.SecondSide || !second.HasPointQueryBreak(a.SecondParameter));

        private sealed class RadialBranch(IntersectionSpan span, ParameterInterval local, BSplineCurve curve, bool fixedRadius)
        {
            private readonly double _startRadius = Radius(curve.ControlPoints[0]);
            private readonly double _endRadius = Radius(curve.ControlPoints[^1]);
            public IntersectionSpan Span { get; } = span;
            public ParameterInterval Local { get; } = local;
            public BSplineCurve Curve { get; } = curve;
            public bool FixedRadius { get; } = fixedRadius;
            public Bounds3d Bounds { get; } = new IntersectionHull(curve).Bounds;
            public double MinimumRadius => Math.Min(_startRadius, _endRadius);
            public double MaximumRadius => Math.Max(_startRadius, _endRadius);
            public bool Increasing => _startRadius <= _endRadius;

            public double AtRadius(double radius)
            {
                if (radius <= MinimumRadius)
                    return Increasing ? 0 : 1;
                if (radius >= MaximumRadius)
                    return Increasing ? 1 : 0;
                var lo = 0d;
                var hi = 1d;
                while (true)
                {
                    var mid = lo + (hi - lo) / 2;
                    if (!(lo < mid && mid < hi))
                        return Math.Abs(Radius(Curve.Evaluate(lo)) - radius) <= Math.Abs(Radius(Curve.Evaluate(hi)) - radius) ? lo : hi;
                    var value = Radius(Curve.Evaluate(mid));
                    if (value == radius)
                        return mid;
                    if ((value < radius) == Increasing)
                        lo = mid;
                    else
                        hi = mid;
                }
            }
        }
    }
}
