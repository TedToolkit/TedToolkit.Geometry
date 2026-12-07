// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_3D_SIGNED_DIRECTED_MINIMIZE in SmCurve.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Finds spatially aligned curve pairs with the smallest signed distance along a direction.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="direction">The finite nonzero direction of a positive connector. Its length is ignored.</param>
    /// <param name="options">The signed distance band, optional upper bound, and result selection.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the other spline, or null for its natural domain.</param>
    /// <param name="transverseTolerance">The finite nonnegative distance allowed between the projected traces.</param>
    /// <returns>Signed minima in ascending distance and then in witness-parameter order.</returns>
    /// <remarks>Pairs are found in the projection orthogonal to the direction. Their original spatial connector
    /// is measured along the normalized direction, including when transverse tolerance admits a nonzero
    /// lateral gap. Coincident projected traces can produce a range with nonlinear parameter correspondence.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or distance option is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairSignedMinimum[] FindSpatialSignedDirectedMinima(BSplineCurve other, Vector3d direction,
        CurvePairSignedMinimumOptions options = default, ParameterInterval? interval = null, ParameterInterval? otherInterval = null,
        double transverseTolerance = 0)
    {
        ArgumentNullException.ThrowIfNull(other);
        var firstDomain = ValidatePairInterval(this, interval, nameof(interval));
        var secondDomain = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        if (!(options.DistanceTolerance >= 0 && double.IsFinite(options.DistanceTolerance)) ||
            options.DistanceLimit is { } bound && !double.IsFinite(bound))
            throw new ArgumentOutOfRangeException(nameof(options));
        if (!(transverseTolerance >= 0 && double.IsFinite(transverseTolerance)))
            throw new ArgumentOutOfRangeException(nameof(transverseTolerance));
        if (!direction.TryNormalizeDirection(out var axis))
            throw new ArgumentException("A finite nonzero direction is required.", nameof(direction));
        return new SpatialSignedDirectedSearch(this, other, axis, options, transverseTolerance).Run(firstDomain, secondDomain);
    }

    private sealed class SpatialSignedDirectedSearch(BSplineCurve first, BSplineCurve second, Vector3d axis,
        CurvePairSignedMinimumOptions options, double transverseTolerance)
    {
        private const double Roundoff = 96 * PointQueryRoundoff;
        private static readonly Vector3d X = new(1, 0, 0);
        private static readonly Vector3d Y = new(0, 1, 0);
        private readonly PointQueryMetric _metric = new(default, axis);
        private readonly ProjectionCoordinates _frame = ProjectionCoordinates.Create(axis);
        private readonly List<CurvePairSignedMinimum> _candidates = [];
        private double _transverseLimit;
        private double _worldRoundoff;
        private double _uResolution;
        private double _vResolution;
        private int _remaining = 200_000;

        public CurvePairSignedMinimum[] Run(ParameterInterval firstDomain, ParameterInterval secondDomain)
        {
            var (a, b, scale) = ProjectCurvePair(first, second, first.Evaluate(firstDomain.Min), _metric, _frame);
            _worldRoundoff = Roundoff * scale;
            _transverseLimit = Math.Clamp(transverseTolerance / scale, Roundoff, 4);
            _uResolution = 1024 * PointQueryRoundoff * firstDomain.Length;
            _vResolution = 1024 * PointQueryRoundoff * secondDomain.Length;
            var treeA = CreateMonotoneTree(a, firstDomain);
            var treeB = CreateMonotoneTree(b, secondDomain);
            new GlobalSolver<IntersectionSpan>().Traverse([treeA, treeB], new(GlobalSearchMode.Intersect, _transverseLimit),
                (branch, _) =>
                {
                    SearchPair(branch[0].Data!, branch[1].Data!);
                    return default;
                });
            if (_candidates.Count == 0)
                return [];
            var best = _candidates.Min(hit => hit.SignedDistance);
            var selected = _candidates.Where(hit => InDistanceBand(hit.SignedDistance, best)).ToArray();
            var ranges = JoinRanges(selected.Where(hit => hit.IsRange));
            var distinct = ranges.Concat(selected.Where(hit => !hit.IsRange && !ranges.Any(range => Contains(range, hit))))
                .OrderBy(hit => hit.SignedDistance).ThenBy(hit => hit.Start.FirstParameter).ThenBy(hit => hit.Start.SecondParameter).ToArray();
            return options.SingleResult && distinct.Length > 1 ? [distinct[0]] : distinct;
        }

        private static SpatialTree<IntersectionSpan> CreateMonotoneTree(BSplineCurve curve, ParameterInterval domain)
        {
            if (domain.Length == 0)
                return CreateBoundedPairTree(curve, domain);
            var spans = new List<SpatialTreeNode<IntersectionSpan>>();
            IntersectionSpan? previous = null;
            foreach (var span in GetProjectedPairSpans(curve, domain))
            {
                var piece = span.Hull.Curve;
                var cuts = CoordinateStationaryParameters(piece, X);
                cuts.UnionWith(CoordinateStationaryParameters(piece, Y));
                var last = 0d;
                foreach (var next in cuts)
                {
                    var range = new ParameterInterval(span.Domain.Evaluate(last), span.Domain.Evaluate(next));
                    if (range.Length == 0)
                        continue;
                    var cropped = last == 0 && next == 1 ? piece : piece.Extract(new(last, next)).Reparameterize(new(0, 1));
                    var part = new IntersectionSpan(curve, cropped, range, domain, SplineKnotSide.Right) { Previous = previous };
                    if (previous is not null)
                        previous.Next = part;
                    previous = part;
                    spans.Add(new(part.Hull.Bounds, part));
                    last = next;
                }
            }
            return SpatialTree<IntersectionSpan>.FromHierarchy(Join(0, spans.Count));

            SpatialTreeNode<IntersectionSpan> Join(int start, int count)
            {
                if (count == 1)
                    return spans[start];
                var left = count / 2;
                return SpatialTreeNode<IntersectionSpan>.Join(Join(start, left), Join(start + left, count - left));
            }
        }

        private void SearchPair(IntersectionSpan a, IntersectionSpan b)
        {
            var flatA = a.IsPoint || a.IsConstantRange;
            var flatB = b.IsPoint || b.IsConstantRange;
            if (flatA || flatB)
            {
                SearchFlatProjection(a, b, flatA, flatB);
                return;
            }
            if (TryReadProjectedLinearOverlap(a, b, _transverseLimit, Roundoff, out var parallel))
            {
                SearchOverlap(a, parallel);
                return;
            }

            var points = new List<IntersectionCandidate>();
            var straight = new List<SplineCurveOverlap>();
            var curved = new List<SplineCurveOverlap>();
            SearchSpanPair(a, b, _transverseLimit, Roundoff, points, straight, curved, ref _remaining);
            foreach (var candidate in points)
            {
                var hit = candidate.Hit;
                var witness = ReadWitness(hit.FirstParameter, hit.SecondParameter, hit.FirstSide, hit.SecondSide);
                Consider(witness, witness, false);
            }
            foreach (var range in straight.Concat(curved))
                SearchOverlap(a, range);
        }

        private void SearchOverlap(IntersectionSpan a, SplineCurveOverlap overlap)
        {
            var start = ToLocal(a.Domain, overlap.FirstParameters.Min);
            var end = ToLocal(a.Domain, overlap.FirstParameters.Max);
            var chord = a.Hull.Curve.Evaluate(end).OffsetFrom(a.Hull.Curve.Evaluate(start));
            // Each branch is monotone in the chosen coordinate. On the common projected trace
            // this coordinate determines the whole projected position.
            var plane = PlaneProjection3d.Parallel(default, Math.Abs(chord.X) >= Math.Abs(chord.Y) ? _frame.X : _frame.Y);
            foreach (var hit in first.FindSignedDirectedMinima(second, plane, axis,
                         options with { SingleResult = false }, overlap.FirstParameters,
                         new ParameterInterval(overlap.SecondStartParameter, overlap.SecondEndParameter)))
                Consider(hit.Start, hit.End, hit.HasIndependentParameters);
        }

        private static double ToLocal(ParameterInterval interval, double parameter) =>
            parameter == interval.Max ? 1 : Math.Clamp((parameter - interval.Min) / interval.Length, 0, 1);

        private void SearchFlatProjection(IntersectionSpan a, IntersectionSpan b, bool flatA, bool flatB)
        {
            if (flatA && flatB)
            {
                AddProduct(a.Hull.Domain, b.Hull.Domain);
                return;
            }
            var flat = flatA ? a : b;
            var free = flatA ? b : a;
            var point = flat.Hull.Start;
            var settings = new CurvePointSearchOptions(CurvePointQuery.Intersect, DistanceTolerance: _transverseLimit);
            foreach (var hit in free.Hull.Curve.SolvePointInSpans(point, settings, free.Hull.Domain))
                AddProduct(flatA ? a.Hull.Domain : hit.Parameters, flatA ? hit.Parameters : b.Hull.Domain);

            void AddProduct(ParameterInterval left, ParameterInterval right)
            {
                foreach (var u in AxialContacts(first, a, left))
                foreach (var v in AxialContacts(second, b, right))
                    Consider(ReadCurvePairWitness(first, second, a, b, u.Min, v.Min),
                        ReadCurvePairWitness(first, second, a, b, u.Max, v.Max),
                        !a.IsPoint && !b.IsPoint && u.Length > 0 && v.Length > 0);
            }
        }

        private ParameterInterval[] AxialContacts(BSplineCurve original, IntersectionSpan span, ParameterInterval local)
        {
            if (span.IsPoint || local.Length == 0)
                return [new(local.Min)];
            var domain = new ParameterInterval(span.Domain.Evaluate(local.Min), span.Domain.Evaluate(local.Max));
            if (domain.Length == 0)
                return [new(local.Min)];
            var curve = original.Extract(domain).Reparameterize(new(0, 1));
            var origin = curve.ControlPoints[0];
            foreach (var control in curve.ControlPoints)
            {
                var offset = control.OffsetFrom(origin);
                if (Math.Abs(offset.Dot(axis)) > Roundoff * offset.Length)
                    return CoordinateStationaryParameters(curve, axis).Select(t => new ParameterInterval(local.Evaluate(t))).ToArray();
            }
            return [local];
        }

        private CurvePairWitness ReadWitness(double u, double v, SplineKnotSide a, SplineKnotSide b) =>
            new(u, v, a, b, first.Evaluate(u, a), second.Evaluate(v, b));

        private void Consider(CurvePairWitness start, CurvePairWitness end, bool independent)
        {
            if (!MeetsTransverseLimit(start) || !MeetsTransverseLimit(end))
                return;
            var signed = end == start ? SignedGap(start) : CheckConstantGap(start, end);
            if (double.IsNaN(signed) || options.DistanceLimit is { } bound && !InDistanceBand(signed, bound))
                return;
            var hit = new CurvePairSignedMinimum(start, end, signed, independent);
            if (!_candidates.Any(candidate => SamePair(start, candidate.Start) && SamePair(end, candidate.End)))
                _candidates.Add(hit);
        }

        private double CheckConstantGap(CurvePairWitness start, CurvePairWitness end)
        {
            var left = SignedGap(start);
            var right = SignedGap(end);
            return SameDistance(left, right) ? left : double.NaN;
        }

        private bool SameDistance(double a, double b) =>
            Math.Abs(a - b) <= _worldRoundoff + Roundoff * Math.Max(Math.Abs(a), Math.Abs(b));

        private double SignedGap(CurvePairWitness witness)
        {
            var signed = witness.SecondPoint.OffsetFrom(witness.FirstPoint).Dot(axis);
            if (!double.IsFinite(signed))
                throw new ArithmeticException("The signed longitudinal distance exceeds the finite coordinate range.");
            return signed;
        }

        private bool MeetsTransverseLimit(CurvePairWitness witness)
        {
            var distance = _metric.Between(witness.SecondPoint, witness.FirstPoint).Length;
            return double.IsFinite(distance) && distance <= transverseTolerance + _worldRoundoff;
        }

        private bool InDistanceBand(double value, double bound) =>
            value <= bound + options.DistanceTolerance + Roundoff * Math.Max(Math.Abs(value), Math.Abs(bound));

        private bool SamePair(CurvePairWitness a, CurvePairWitness b) =>
            Math.Abs(a.FirstParameter - b.FirstParameter) <= _uResolution &&
            Math.Abs(a.SecondParameter - b.SecondParameter) <= _vResolution &&
            (a.FirstSide == b.FirstSide || !first.HasPointQueryBreak(a.FirstParameter)) &&
            (a.SecondSide == b.SecondSide || !second.HasPointQueryBreak(a.SecondParameter));

        private bool Contains(CurvePairSignedMinimum range, CurvePairSignedMinimum point) =>
            SamePair(range.Start, point.Start) || SamePair(range.End, point.Start) ||
            SameDistance(point.SignedDistance, range.SignedDistance) &&
            new ParameterInterval(range.Start.FirstParameter, range.End.FirstParameter).Contains(point.Start.FirstParameter, _uResolution) &&
            new ParameterInterval(range.Start.SecondParameter, range.End.SecondParameter).Contains(point.Start.SecondParameter, _vResolution) &&
            !first.HasPointQueryBreak(point.Start.FirstParameter) && !second.HasPointQueryBreak(point.Start.SecondParameter);

        private List<CurvePairSignedMinimum> JoinRanges(IEnumerable<CurvePairSignedMinimum> ranges)
        {
            var joined = new List<CurvePairSignedMinimum>();
            foreach (var range in ranges.OrderBy(hit => hit.Start.FirstParameter).ThenBy(hit => hit.Start.SecondParameter))
            {
                var index = joined.FindIndex(previous => !previous.HasIndependentParameters && !range.HasIndependentParameters &&
                    SameDistance(previous.SignedDistance, range.SignedDistance) && SamePair(previous.End, range.Start) &&
                    Math.Sign(previous.End.FirstParameter - previous.Start.FirstParameter) ==
                    Math.Sign(range.End.FirstParameter - range.Start.FirstParameter) &&
                    Math.Sign(previous.End.SecondParameter - previous.Start.SecondParameter) ==
                    Math.Sign(range.End.SecondParameter - range.Start.SecondParameter));
                if (index < 0)
                    joined.Add(range);
                else
                    joined[index] = joined[index] with { End = range.End };
            }
            return joined;
        }
    }
}
