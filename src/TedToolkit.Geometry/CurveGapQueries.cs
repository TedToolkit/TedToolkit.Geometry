// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCurve::CurveMaxDistanceBetween in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls directed gap sampling on a bounded curve.</summary>
/// <param name="SampleCount">Zero uses a knot-aware grid and locally refines sampled peaks. Otherwise use two or more uniform sites.</param>
/// <param name="ReverseTraversal">Samples from the upper parameter toward the lower parameter.</param>
/// <param name="StopAbove">An optional finite nonnegative distance. The first measured gap above it ends the search.</param>
public readonly record struct CurveGapSearchOptions(int SampleCount = 0, bool ReverseTraversal = false, double? StopAbove = null);

/// <summary>A sampled directed gap and its pair of curve positions.</summary>
/// <param name="ClosestTarget">The closest point found on the bounded target at the reported sample.</param>
/// <param name="SampleParameter">The parameter on the sampled curve.</param>
/// <param name="SampleSide">The evaluation side on the sampled curve.</param>
/// <param name="SamplePoint">The position on the sampled curve.</param>
/// <param name="HasOrderReversal">Whether a target parameter decreased during the ordered sample pass.</param>
/// <param name="ExceededLimit">Whether a measured gap exceeded the supplied stopping distance.</param>
/// <param name="SamplesEvaluated">The number of measured gaps, including refinement samples.</param>
public readonly record struct CurveGapResult(CurvePointSolution ClosestTarget, double SampleParameter, SplineKnotSide SampleSide,
    Point3d SamplePoint, bool HasOrderReversal, bool ExceededLimit, int SamplesEvaluated)
{
    /// <summary>Gets the Euclidean distance between the two reported positions.</summary>
    public double Distance => ClosestTarget.Distance;
}

/// <summary>Measures directed separation between bounded curve traces.</summary>
public static partial class CurveGapQueries
{
    private const double Roundoff = 2.220446049250313e-16;

    /// <summary>Estimates the largest distance from this sampled curve to a bounded target curve.</summary>
    /// <param name="sampled">The curve to sample.</param>
    /// <param name="target">The curve used for bounded closest-point queries.</param>
    /// <param name="sampledInterval">The closed sample domain, or null for the natural domain.</param>
    /// <param name="targetInterval">The closed target domain, or null for the natural domain.</param>
    /// <param name="options">Sampling resolution, traversal order, and optional early exit.</param>
    /// <returns>The largest measured gap, or the first measured gap above the stopping distance.</returns>
    /// <remarks>
    /// Closest points are searched over the entire target interval. Near ties favor the target parameter
    /// predicted by the normalized sample traversal. The target is considered in increasing parameter order.
    /// A point domain uses one sample. A pair of single-span lines uses its sample endpoints.
    /// Comparing the same curve and interval uses the midpoint and identity parameter correspondence.
    /// The knot-aware mode refines local peaks but gives a numerical estimate of the directed gap.
    /// </remarks>
    /// <exception cref="ArgumentNullException">A curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval, sample count, or stopping distance is invalid.</exception>
    /// <exception cref="NotSupportedException">The target has no bounded closest-point solver.</exception>
    /// <exception cref="ArithmeticException">The evaluated geometry or gap exceeds the finite coordinate range.</exception>
    public static CurveGapResult EstimateMaximumGapTo(this ICurve3d sampled, ICurve3d target,
        ParameterInterval? sampledInterval = null, ParameterInterval? targetInterval = null, CurveGapSearchOptions options = default)
    {
        ArgumentNullException.ThrowIfNull(sampled);
        ArgumentNullException.ThrowIfNull(target);
        ValidateOptions(options);
        var sampleDomain = ValidateInterval(sampled, sampledInterval, nameof(sampledInterval));
        var targetDomain = ValidateInterval(target, targetInterval, nameof(targetInterval));
        if (ReferenceEquals(sampled, target) && sampleDomain == targetDomain)
        {
            var middle = sampleDomain.Evaluate(.5);
            var side = SampleSide(sampled, sampleDomain, middle);
            var position = sampled.Evaluate(middle, side);
            if (!position.IsFinite)
                throw new ArithmeticException("The sample has no finite position.");
            return new(new(new(middle), position, 0) { Side = side }, middle, side, position,
                options.ReverseTraversal && sampleDomain.Length > 0, false, 1);
        }

        var projection = new CurveGapProjection(target, sampleDomain, targetDomain, options.ReverseTraversal);
        var search = new GapSearch<CurvePointSolution>(sampled, sampleDomain, options, projection.Measure);
        var (best, exceeded, count) = search.Run(IsSingleLine(sampled) && IsSingleLine(target),
            () => ReadInteriorKnots(target, targetDomain).Count);
        return new(best.Witness, best.Parameter, best.Side, best.Point, projection.HasOrderReversal, exceeded, count);
    }

    private static void ValidateOptions(CurveGapSearchOptions options)
    {
        if (options.SampleCount < 0 || options.SampleCount == 1 ||
            options.StopAbove is { } limit && !(limit >= 0 && double.IsFinite(limit)))
            throw new ArgumentOutOfRangeException(nameof(options));
    }

    internal static ParameterInterval ValidateInterval(ICurve3d curve, ParameterInterval? interval, string name)
    {
        var domain = interval ?? ParameterInterval.FromEndpoints(curve.DomainStart, curve.DomainEnd);
        if (!(curve.DomainStart <= domain.Min && domain.Min <= domain.Max && domain.Max <= curve.DomainEnd &&
              double.IsFinite(domain.Length)))
            throw new ArgumentOutOfRangeException(name, "The interval must be finite and lie inside the curve's natural domain.");
        return domain;
    }

    internal static SplineKnotSide SampleSide(ICurve3d curve, ParameterInterval domain, double parameter) =>
        parameter == domain.Max && (domain.Length > 0 || parameter == curve.DomainEnd) ? SplineKnotSide.Left : SplineKnotSide.Right;

    private static bool IsSingleLine(ICurve3d curve) =>
        curve is LineSegment3d or Line3d or BSplineCurve { Degree: 1, ControlPoints.Length: 2 };

    private static SortedSet<double> ReadInteriorKnots(ICurve3d curve, ParameterInterval domain)
    {
        ReadOnlySpan<double> knots = curve switch
        {
            BSplineCurve spline => spline.Knots,
            HomogeneousBSplineCurve homogeneous => homogeneous.Knots,
            CompositeCurve3d composite => composite.GetKnots(domain),
            OffsetCurve3d offset => offset.GetKnots(domain),
            _ => [],
        };
        var result = new SortedSet<double>();
        foreach (var knot in knots)
            if (domain.Min < knot && knot < domain.Max)
                result.Add(knot);
        return result;
    }

    private readonly record struct GapSample<TWitness>(TWitness Witness, double Parameter, SplineKnotSide Side, Point3d Point, double Distance);

    private sealed class GapSearch<TWitness>(ICurve3d sampled, ParameterInterval sampleDomain, CurveGapSearchOptions options,
        Func<Point3d, double, bool, (TWitness Witness, double Distance)> project)
    {
        private GapSample<TWitness> _best;
        private int _samplesEvaluated;
        private bool _exceededLimit;

        public (GapSample<TWitness> Best, bool ExceededLimit, int SamplesEvaluated) Run(bool endpointsOnly, Func<int> countTargetKnots)
        {
            if (sampleDomain.Length == 0)
                Evaluate(sampleDomain.Min, SampleSide(sampled, sampleDomain, sampleDomain.Min), ordered: true);
            else if (endpointsOnly)
                VisitUniformSites(2);
            else if (options.SampleCount != 0)
                VisitUniformSites(options.SampleCount);
            else
                VisitKnotAwareSites(countTargetKnots());
            return (_best, _exceededLimit, _samplesEvaluated);
        }

        private void VisitUniformSites(int count)
        {
            var previous = double.NaN;
            for (var i = 0; i < count && !_exceededLimit; i++)
            {
                var fraction = (options.ReverseTraversal ? count - 1 - i : i) / (count - 1d);
                var parameter = sampleDomain.Evaluate(fraction);
                if (parameter == previous)
                    continue;
                Evaluate(parameter, SampleSide(sampled, sampleDomain, parameter), ordered: true);
                previous = parameter;
            }
        }

        private void VisitKnotAwareSites(int targetKnotCount)
        {
            var knots = ReadInteriorKnots(sampled, sampleDomain);
            var count = checked(26 + knots.Count + targetKnotCount);
            var sites = new SortedSet<double>(knots) { sampleDomain.Min, sampleDomain.Max };
            var previous = sampleDomain.Min;
            foreach (var next in knots.Append(sampleDomain.Max))
            {
                sites.Add(previous + (next - previous) / 2);
                previous = next;
            }
            for (var i = 1; i < count - 1; i++)
                sites.Add(sampleDomain.Evaluate(i / (count - 1d)));

            var measured = new List<GapSample<TWitness>>(sites.Count);
            var firstSide = options.ReverseTraversal ? SplineKnotSide.Right : SplineKnotSide.Left;
            var lastSide = options.ReverseTraversal ? SplineKnotSide.Left : SplineKnotSide.Right;
            IEnumerable<double> ordered = options.ReverseTraversal ? sites.Reverse() : sites;
            foreach (var parameter in ordered)
            {
                var atKnot = knots.Contains(parameter);
                if (atKnot)
                {
                    measured.Add(Evaluate(parameter, firstSide, ordered: true));
                    if (_exceededLimit)
                        return;
                }
                measured.Add(Evaluate(parameter, atKnot ? lastSide : SampleSide(sampled, sampleDomain, parameter), ordered: true));
                if (_exceededLimit)
                    return;
            }

            for (var i = 0; i < measured.Count && !_exceededLimit; i++)
            {
                var current = measured[i];
                var left = measured[Math.Max(0, i - 1)];
                var right = measured[Math.Min(measured.Count - 1, i + 1)];
                var floor = 32 * Roundoff * Math.Max(current.Distance, Math.Max(left.Distance, right.Distance));
                if (current.Distance >= Math.Max(left.Distance, right.Distance) &&
                    current.Distance - Math.Min(left.Distance, right.Distance) > floor)
                    RefinePeak(new(left.Parameter, right.Parameter));
            }
        }

        private void RefinePeak(ParameterInterval bracket)
        {
            const double innerFraction = .38196601125010515;
            var lower = bracket.Min;
            var upper = bracket.Max;
            var left = bracket.Evaluate(innerFraction);
            var right = bracket.Evaluate(1 - innerFraction);
            if (!(lower < left && left < right && right < upper))
                return;
            var distanceLeft = DistanceAt(left);
            if (_exceededLimit)
                return;
            var distanceRight = DistanceAt(right);
            for (var i = 0; i < 48 && !_exceededLimit; i++)
            {
                if (distanceLeft >= distanceRight)
                {
                    upper = right;
                    (right, distanceRight) = (left, distanceLeft);
                    left = lower + (upper - lower) * innerFraction;
                    if (!(lower < left && left < right))
                        return;
                    distanceLeft = DistanceAt(left);
                }
                else
                {
                    lower = left;
                    (left, distanceLeft) = (right, distanceRight);
                    right = lower + (upper - lower) * (1 - innerFraction);
                    if (!(left < right && right < upper))
                        return;
                    distanceRight = DistanceAt(right);
                }
            }

            double DistanceAt(double parameter) => Evaluate(parameter, SplineKnotSide.Right, ordered: false).Distance;
        }

        private GapSample<TWitness> Evaluate(double parameter, SplineKnotSide side, bool ordered)
        {
            var sample = sampled.Evaluate(parameter, side);
            if (!sample.IsFinite)
                throw new ArithmeticException("The sample has no finite position.");
            var (closest, distance) = project(sample, parameter, ordered);
            var result = new GapSample<TWitness>(closest, parameter, side, sample, distance);
            if (_samplesEvaluated++ == 0 || result.Distance > _best.Distance)
                _best = result;
            _exceededLimit = options.StopAbove is { } limit && result.Distance > limit;
            return result;
        }
    }

    private sealed class CurveGapProjection(ICurve3d target, ParameterInterval sampleDomain, ParameterInterval targetDomain, bool reverse)
    {
        private readonly ICurve3d _projectionCurve = target is BSplineCurve spline && targetDomain.Length > 0
            ? spline.RefinePointQuerySpans(targetDomain) : target;
        private double _previousTarget;
        private bool _hasPreviousTarget;
        public bool HasOrderReversal { get; private set; }

        public (CurvePointSolution Witness, double Distance) Measure(Point3d sample, double parameter, bool ordered)
        {
            var fraction = sampleDomain.Length > 0 ? (parameter - sampleDomain.Min) / sampleDomain.Length : .5;
            var predicted = targetDomain.Evaluate(reverse ? 1 - fraction : fraction);
            var closest = FindClosest(sample, predicted);
            var targetParameter = closest.Parameters.Min;
            if (ordered)
            {
                var parameterFloor = 32 * Roundoff * targetDomain.Length;
                if (_hasPreviousTarget && _previousTarget - targetParameter > parameterFloor)
                    HasOrderReversal = true;
                _previousTarget = targetParameter;
                _hasPreviousTarget = true;
            }
            return (closest, closest.Distance);
        }

        private CurvePointSolution FindClosest(Point3d point, double predicted)
        {
            if (targetDomain.Length == 0)
                return ReadTargetPoint(targetDomain.Min, SampleSide(target, targetDomain, targetDomain.Min), point);

            var candidates = _projectionCurve.SolvePoint(point, interval: targetDomain);
            if (candidates.Length == 0)
                throw new ArithmeticException("The bounded closest-point query returned no solution.");
            var selected = candidates[0];
            var parameter = selected.Parameters.Clamp(predicted);
            var bestGap = Math.Abs(parameter - predicted);
            foreach (var candidate in candidates.AsSpan(1))
            {
                var next = candidate.Parameters.Clamp(predicted);
                var gap = Math.Abs(next - predicted);
                if (gap >= bestGap)
                    continue;
                selected = candidate;
                parameter = next;
                bestGap = gap;
            }
            var side = parameter == selected.Parameters.Min ? selected.Side :
                parameter == selected.Parameters.Max ? SplineKnotSide.Left : SplineKnotSide.Right;
            return ReadTargetPoint(parameter, side, point);
        }

        private CurvePointSolution ReadTargetPoint(double parameter, SplineKnotSide side, Point3d sample)
        {
            var position = target.Evaluate(parameter, side);
            var distance = position.OffsetFrom(sample).Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The measured gap exceeds the finite coordinate range.");
            return new(new(parameter), position, distance) { Side = side };
        }
    }
}
