// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the point and curve bounds in heal/stitch/bounds.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    private const int CorrespondenceCells = 64;

    /// <summary>Bounds the largest separation between paired points on two bounded curves.</summary>
    /// <param name="first">The first curve.</param>
    /// <param name="firstRange">The selected interval of the first curve.</param>
    /// <param name="second">The second curve.</param>
    /// <param name="secondRange">The selected interval of the second curve.</param>
    /// <param name="upperBound">The certified upper bound in model units on success.</param>
    /// <param name="reverseSecond">Pairs the first interval's start with the second interval's end.</param>
    /// <param name="cancellationToken">Cancels enclosure and subdivision work.</param>
    /// <returns>True when both curve ranges have finite enclosures.</returns>
    /// <remarks>Parameters pair at equal normalized fractions. This bounds both directed Hausdorff
    /// distances and can exceed the actual distance if the curves have different speeds. Positive-weight
    /// splines, lines and supported analytic curves can be enclosed without sampled fits.</remarks>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    /// <exception cref="OperationCanceledException">The computation was canceled.</exception>
    public static bool TryBoundCorrespondenceGap(this ICurve3d first, ParameterInterval firstRange,
        ICurve3d second, ParameterInterval secondRange, out double upperBound, bool reverseSecond = false,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        cancellationToken.ThrowIfCancellationRequested();
        upperBound = 0;
        if (!IsActiveRange(first, firstRange) || !IsActiveRange(second, secondRange))
            return false;

        if (firstRange == secondRange)
        {
            if (TryBoundAlignedSplineControls(first, second, out upperBound, reverseSecond ? firstRange : null))
                return true;
            if (!reverseSecond && first is RationalConic2d a && second is RationalConic2d b &&
                a.TryEncloseDifference(b, firstRange, out var delta))
                return TryGetLength(delta, out upperBound);
        }

        try
        {
            if (HasSplineParameter(first) && HasSplineParameter(second) &&
                CertifiedCurveSegments.TryRead(first, firstRange, reversed: false, subdivisionDepth: 0, out var left) && left.Count == 1 &&
                CertifiedCurveSegments.TryRead(second, secondRange, reverseSecond, subdivisionDepth: 0, out var right) && right.Count == 1 &&
                TryBoundBezierPair(left[0], right[0], cancellationToken, out var netBound) &&
                TryBoundEndpoints(first, firstRange, second, secondRange, reverseSecond, out var endpointBound))
            {
                upperBound = Math.Max(netBound, endpointBound);
                return true;
            }

            if (first is not RationalConic2d && second is not RationalConic2d &&
                (IsCorrespondenceSpline(first) || IsCorrespondenceSpline(second)))
                return TryBoundCenteredPair(first, firstRange, second, secondRange, reverseSecond, cancellationToken, out upperBound);

            var candidate = 0d;
            for (var i = 0; i < CorrespondenceCells; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var part = new Interval(i / (double)CorrespondenceCells, (i + 1d) / CorrespondenceCells);
                var firstPart = Map(firstRange, part, reversed: false);
                var secondPart = Map(secondRange, part, reverseSecond);
                if (!TryEncloseCurve(first, firstPart, out var a) || !TryEncloseCurve(second, secondPart, out var b) ||
                    !TryGetLength(TightDifference(a, b), out var length))
                    return false;
                candidate = Math.Max(candidate, length);
            }
            upperBound = candidate;
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    /// <summary>Bounds the distance from every point in the curve interval to a fixed point.</summary>
    /// <param name="curve">The curve to enclose.</param>
    /// <param name="range">The closed active curve interval. A singleton encloses the value and any included knot limits.</param>
    /// <param name="point">The finite comparison point.</param>
    /// <param name="upperBound">The certified upper bound in model units on success.</param>
    /// <returns>True when the curve interval and distance admit finite enclosures.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    public static bool TryBoundDistanceToPoint(this ICurve3d curve, ParameterInterval range, Point3d point, out double upperBound)
    {
        ArgumentNullException.ThrowIfNull(curve);
        upperBound = 0;
        if (!point.IsFinite || !IsActiveRange(curve, range))
            return false;
        try
        {
            return TryEncloseCurve(curve, range, out var box) && TryGetLength(TightDifference(box, new(point)), out upperBound);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    internal static bool TryBoundAlignedSplineControls(ICurve3d first, ICurve3d second, out double bound,
        ParameterInterval? reflectedRange = null)
    {
        bound = 0;
        if (first is not BSplineCurve a || second is not BSplineCurve b || a.Degree != b.Degree ||
            a.Knots.Length != b.Knots.Length || a.Weights.Length != b.Weights.Length)
            return false;
        if (reflectedRange is { } range)
        {
            // Compare exact sums so rounding cannot make different knot layouts appear symmetric.
            var ends = FloatingPointExpansion.AddWithResidual(range.Min, range.Max);
            if (!double.IsFinite(ends.Sum) || !double.IsFinite(ends.Residual))
                return false;
            for (var i = 0; i < a.Knots.Length; i++)
                if (FloatingPointExpansion.AddWithResidual(a.Knots[i], b.Knots[^(i + 1)]) != ends)
                    return false;
            for (var i = 0; i < a.Weights.Length; i++)
                if (a.Weights[i] != b.Weights[^(i + 1)])
                    return false;
        }
        else if (!a.Knots.SequenceEqual(b.Knots) || !a.Weights.SequenceEqual(b.Weights))
            return false;

        var controls = a.ControlPoints;
        for (var i = 0; i < controls.Length; i++)
        {
            // The same positive rational basis makes each point difference a convex combination
            // of the control differences, including on clipped intervals.
            var other = reflectedRange is not null ? b.ControlPoints[^(i + 1)] : b.ControlPoints[i];
            if (!TryGetLength(TightDifference(new(controls[i]), new(other)), out var upper))
                return false;
            bound = Math.Max(bound, upper);
        }
        return true;
    }

    internal static bool TryEncloseCurve(ICurve3d curve, ParameterInterval range, out RoundedVector3d bounds)
    {
        if (curve is RationalConic2d conic)
            return conic.TryEnclose(range, out bounds);
        bounds = default;
        if (range.Min == range.Max)
        {
            if (!CertifiedCurveSegments.TryGetPoint(curve, range.Min, SplineKnotSide.Left, out var left) ||
                !CertifiedCurveSegments.TryGetPoint(curve, range.Min, SplineKnotSide.Right, out var right))
                return false;
            bounds = Union(left, right);
            return true;
        }
        if (!CertifiedCurveSegments.TryReadProfile(curve, range, out var nets))
            return false;
        var any = false;
        foreach (var net in nets)
        foreach (var control in net)
        {
            var point = control.Project();
            if (!point.IsFinite)
                return false;
            bounds = any ? Union(bounds, point) : point;
            any = true;
        }
        return any;
    }

    private static bool TryBoundEndpoints(ICurve3d first, ParameterInterval a, ICurve3d second, ParameterInterval b,
        bool reverseSecond, out double bound)
    {
        bound = 0;
        if (!TryEncloseCurve(first, new(a.Min), out var firstStart) || !TryEncloseCurve(first, new(a.Max), out var firstEnd) ||
            !TryEncloseCurve(second, new(reverseSecond ? b.Max : b.Min), out var secondStart) ||
            !TryEncloseCurve(second, new(reverseSecond ? b.Min : b.Max), out var secondEnd) ||
            !TryGetLength(TightDifference(firstStart, secondStart), out var start) ||
            !TryGetLength(TightDifference(firstEnd, secondEnd), out var end))
            return false;
        bound = Math.Max(start, end);
        return true;
    }

    // Compare corresponding cells without repeatedly converting either whole control polygon.
    // A cut at a positional break would also need its omitted one-sided endpoint value.
    internal static bool TryProveSplineCorrespondence(BSplineCurve first, BSplineCurve second, ParameterInterval range,
        double limit, CancellationToken cancellationToken, out double upperBound)
    {
        upperBound = 0;
        if (!(range.Length > 0 && limit >= 0 && double.IsFinite(limit)) ||
            !IsActiveRange(first, range) || !IsActiveRange(second, range) ||
            CutsPositionBreak(first, range.Min) || CutsPositionBreak(first, range.Max) ||
            CutsPositionBreak(second, range.Min) || CutsPositionBreak(second, range.Max))
            return false;

        var firstControls = CertifiedCurveSegments.ReadCartesianControls(first);
        var secondControls = CertifiedCurveSegments.ReadCartesianControls(second);
        var firstKnots = first.Knots;
        var secondKnots = second.Knots;
        var firstArguments = new double[first.Degree];
        var secondArguments = new double[second.Degree];
        var firstWork = new RoundedSplineControl[first.Degree + 1];
        var secondWork = new RoundedSplineControl[second.Degree + 1];
        var bound = 0d;
        for (var from = range.Min; from < range.Max;)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = SplineBasis.FindSpan(firstKnots, first.Degree, from);
            var b = SplineBasis.FindSpan(secondKnots, second.Degree, from);
            var to = Math.Min(range.Max, Math.Min(firstKnots[a + 1], secondKnots[b + 1]));
            if (!(to > from))
                return false;
            var netA = CertifiedCurveSegments.ExtractSpan(firstControls, firstKnots, a, from, to, firstArguments, firstWork);
            var netB = CertifiedCurveSegments.ExtractSpan(secondControls, secondKnots, b, from, to, secondArguments, secondWork);
            if (!TryBoundBezierControls(netA, netB, out var gap) ||
                (gap > limit && (!TryBoundBezierPair(netA, netB, cancellationToken, out gap) || gap > limit)))
                return false;
            bound = Math.Max(bound, gap);
            from = to;
        }
        upperBound = bound;
        return true;

        static bool CutsPositionBreak(BSplineCurve curve, double parameter) =>
            curve.DomainStart < parameter && parameter < curve.DomainEnd &&
            SplineBasis.ReadKnotMultiplicity(curve.Knots, parameter) > curve.Degree;
    }

    internal static bool TryBoundBezierPair(RoundedSplineControl[] first, RoundedSplineControl[] second,
        CancellationToken token, out double upperBound)
    {
        upperBound = 0;
        if (!TryBoundBezierControls(first, second, out var whole))
            return false;
        if (whole <= 1e-12 || (first.Length <= 2 && second.Length <= 2 && first.All(control => control.Weight == (Interval)1) &&
            second.All(control => control.Weight == (Interval)1)))
        {
            upperBound = whole;
            return true;
        }

        // Common subdivision preserves the affine pairing, including the reversal already applied to the net.
        const int depthLimit = 4;
        var pending = new Stack<(RoundedSplineControl[] A, RoundedSplineControl[] B, int Depth)>();
        pending.Push((first, second, 0));
        while (pending.TryPop(out var node))
        {
            token.ThrowIfCancellationRequested();
            if (node.Depth == depthLimit)
            {
                if (!TryBoundBezierControls(node.A, node.B, out var bound))
                    return false;
                upperBound = Math.Max(upperBound, bound);
                continue;
            }
            var (leftA, rightA) = BSplineSurface.BisectControlGrid(node.A, node.A.Length - 1, 0, alongU: true);
            var (leftB, rightB) = BSplineSurface.BisectControlGrid(node.B, node.B.Length - 1, 0, alongU: true);
            pending.Push((leftA, leftB, node.Depth + 1));
            pending.Push((rightA, rightB, node.Depth + 1));
        }
        upperBound = Math.Min(whole, upperBound);
        return true;
    }

    private static bool TryBoundBezierControls(ReadOnlySpan<RoundedSplineControl> first, ReadOnlySpan<RoundedSplineControl> second,
        out double bound)
    {
        bound = 0;
        var m = first.Length - 1;
        var n = second.Length - 1;
        var width = Math.Min(m, n) + 1;
        Span<Interval> factors = width <= 64 ? stackalloc Interval[width] : new Interval[width];
        for (var k = 0; k <= m + n; k++)
        {
            var start = RoundedBernstein.FillProductWeights(m, n, k, factors, out var count);
            var x = default(Interval);
            var y = default(Interval);
            var z = default(Interval);
            var product = default(Interval);
            for (var i = 0; i < count; i++)
            {
                var a = first[start + i];
                var b = second[k - start - i];
                var factor = factors[i];
                product = product.TightAdd(factor.TightMultiply(a.Weight).TightMultiply(b.Weight));
                x = x.TightAdd(Residual(a.X, b.X));
                y = y.TightAdd(Residual(a.Y, b.Y));
                z = z.TightAdd(Residual(a.Z, b.Z));

                Interval Residual(Interval p, Interval q) =>
                    p.TightMultiply(b.Weight).TightSubtract(q.TightMultiply(a.Weight)).TightMultiply(factor);
            }
            // After cross multiplication the residual is itself rational Bézier with positive weights.
            if (!(product.Low > 0) || !TryGetLength(new(x.TightDivide(product), y.TightDivide(product), z.TightDivide(product)), out var length))
                return false;
            bound = Math.Max(bound, length);
        }
        return true;
    }

    private static bool IsCorrespondenceSpline(ICurve3d curve) =>
        curve is BSplineCurve or BSplineCurve2d or HomogeneousBSplineCurve or HomogeneousBSplineCurve2d;

    // heal/stitch/bounds.rs::centred. One work budget for the pair. Never replace a
    // cell by its children unless the entire next breadth level fits in the budget.
    private static bool TryBoundCenteredPair(ICurve3d first, ParameterInterval firstRange, ICurve3d second,
        ParameterInterval secondRange, bool reverseSecond, CancellationToken token, out double upperBound)
    {
        const int initial = 32, budget = 4096, depthLimit = 24;
        upperBound = 0;
        var p = new CorrespondenceCurve(first, firstRange, false);
        var q = new CorrespondenceCurve(second, secondRange, reverseSecond);
        var cells = new List<Interval>(initial);
        for (var i = 0; i < initial; i++)
            cells.Add(new(i / (double)initial, (i + 1d) / initial));
        var upper = 0d;
        var used = 0;
        var pending = new List<(Interval Range, double Bound)>();
        for (var level = 0; cells.Count > 0; level++)
        {
            pending.Clear();
            foreach (var cell in cells)
            {
                token.ThrowIfCancellationRequested();
                used++;
                if (!p.Read(cell, token, out var x, out var a) || !q.Read(cell, token, out var y, out var b) ||
                    !TryGetLength(TightDifference(x, y), out var bound))
                    return false;

                var middle = (cell.Low + cell.High) * .5;
                var small = false;
                if (a is { } da && b is { } db)
                {
                    if (!p.Read(middle, token, out var left, out _) || !q.Read(middle, token, out var right, out _))
                        return false;

                    // On a continuous piecewise-smooth cell the mean-value form cancels
                    // common motion. The rates already include each signed chart length.
                    var slope = TightDifference(da, db) * (cell - middle);
                    var centered = TightDifference(left, right) + slope;
                    if (TryGetLength(slope, out var spread) && TryGetLength(centered, out var tight))
                    {
                        bound = Math.Min(bound, tight);
                        small = spread <= 1e-3 * bound;
                    }
                }
                if (small || level == depthLimit || !(cell.Low < middle && middle < cell.High))
                    upper = Math.Max(upper, bound);
                else
                    pending.Add((cell, bound));
            }
            pending.RemoveAll(item => item.Bound <= upper);
            if (used + 2 * pending.Count > budget)
            {
                foreach (var item in pending)
                    upper = Math.Max(upper, item.Bound);
                break;
            }
            cells.Clear();
            foreach (var (cell, _) in pending)
            {
                var middle = .5 * (cell.Low + cell.High);
                cells.Add(new(cell.Low, middle));
                cells.Add(new(middle, cell.High));
            }
        }
        upperBound = upper;
        return true;
    }

    // Celled::of. The immutable spline already owns a validated knot vector and
    // finite Cartesian poles. Normalize rational controls once per operand. Every
    // subsequent enclosure takes only the spans meeting that cell, including both
    // one-sided limits at a break. The scratch storage belongs to this call only.
    private sealed class CorrespondenceCurve
    {
        private readonly ICurve3d _curve;
        private readonly ParameterInterval _domain;
        private readonly bool _reversed;
        private readonly Interval _clock;
        private readonly RoundedSplineControl[]? _controls;
        private readonly double[] _knots = [];
        private readonly double[] _arguments = [];
        private readonly RoundedSplineControl[] _work = [];

        internal CorrespondenceCurve(ICurve3d curve, ParameterInterval domain, bool reversed)
        {
            _curve = curve;
            _domain = domain;
            _reversed = reversed;
            _clock = reversed ? ((Interval)domain.Min).TightSubtract(domain.Max)
                : ((Interval)domain.Max).TightSubtract(domain.Min);
            var homogeneous = curve switch
            {
                BSplineCurve2d planar => planar.EmbeddedCurve,
                HomogeneousBSplineCurve2d weighted => weighted.EmbeddedCurve,
                HomogeneousBSplineCurve spline => spline,
                _ => null,
            };
            if (curve is BSplineCurve cartesian)
            {
                _controls = CertifiedCurveSegments.ReadCartesianControls(cartesian);
                _knots = cartesian.Knots.ToArray();
                _arguments = new double[cartesian.Degree];
            }
            else if (homogeneous is not null)
            {
                var poles = homogeneous.ControlPoints;
                var packed = new RoundedSplineControl[poles.Length];
                for (var i = 0; i < poles.Length; i++)
                {
                    var p = poles[i];
                    if (!(p.Weight > 0))
                        return;
                    packed[i] = new(p.Numerator.X, p.Numerator.Y, p.Numerator.Z, p.Weight);
                }
                _controls = packed;
                _knots = homogeneous.Knots.ToArray();
                _arguments = new double[homogeneous.Degree];
            }
            if (_controls is not null)
                _work = new RoundedSplineControl[_arguments.Length + 1];
        }

        internal bool Read(Interval fraction, CancellationToken token, out RoundedVector3d box, out RoundedVector3d? rate)
        {
            var range = Map(_domain, fraction, _reversed);
            rate = null;
            if (_controls is null)
            {
                if (_curve is LineSegment3d segment)
                    rate = TightDifference(new(segment.End), new(segment.Start)) * _clock;
                else if (_curve is Line3d line)
                    rate = new RoundedVector3d(line.Direction) * _clock;
                return TryEncloseCurve(_curve, range, out box);
            }

            box = default;
            if (!IsActiveRange(_curve, range))
                return false;
            var knots = _knots;
            var degree = _arguments.Length;
            var first = SplineBasis.FindSpan(knots, degree, range.Min, SplineKnotSide.Left);
            var last = SplineBasis.FindSpan(knots, degree, range.Max, SplineKnotSide.Right);
            var continuous = fraction.Low != fraction.High &&
                (range.Min > _curve.DomainStart || knots[0] == _curve.DomainStart) &&
                (range.Max < _curve.DomainEnd || knots[^1] == _curve.DomainEnd);
            var found = false;
            for (var span = first; span <= last; span++)
            {
                token.ThrowIfCancellationRequested();
                if (!(knots[span] < knots[span + 1]))
                    continue;
                var from = Math.Max(knots[span], range.Min);
                var to = Math.Min(knots[span + 1], range.Max);
                var net = CertifiedCurveSegments.ExtractSpan(_controls, knots, span, from, to, _arguments, _work);
                if (!RoundedSplineControl.TryMakeWeightsPositive(net))
                {
                    rate = null;
                    return TryEncloseCurve(_curve, range, out box);
                }
                var part = net[0].Project();
                foreach (var pole in net.AsSpan(1))
                    part = Union(part, pole.Project());
                if (!part.IsFinite)
                    return false;
                box = found ? Union(box, part) : part;
                found = true;

                // A jump prevents a derivative argument even when it lies exactly
                // at a cut. The plain enclosure still includes both adjacent limits.
                if (span > first && knots[span - degree] == knots[span])
                    continuous = false;
                if (!continuous || from == to || degree == 0)
                    continue;
                var velocity = ReadSpanRate(_controls, knots, degree, span, part) * _clock;
                rate = rate is { } previous ? Union(previous, velocity) : velocity;
            }
            if (!continuous || range.Min == range.Max || rate is not { IsFinite: true })
                rate = null;
            return found;
        }

        // Differentiate the original homogeneous poles on the active span. Taking
        // tiny differences of the clipped controls instead would lose the derivative
        // where a rounded cell barely touches the neighboring knot. For P = H/W the
        // quotient rule gives P' = (H' - P W') / W, with P enclosed by the clipped hull.
        private static RoundedVector3d ReadSpanRate(ReadOnlySpan<RoundedSplineControl> poles, ReadOnlySpan<double> knots,
            int degree, int span, RoundedVector3d positions)
        {
            var first = span - degree;
            var weight = poles[first].Weight;
            var derivative = default(RoundedVector3d);
            var weightDerivative = default(Interval);
            for (var i = first; i < span; i++)
            {
                var step = ((Interval)knots[i + degree + 1]).TightSubtract(knots[i + 1]);
                var scale = ((Interval)degree).TightDivide(step);
                var a = poles[i];
                var b = poles[i + 1];
                var slope = TightDifference(new(b.X, b.Y, b.Z), new(a.X, a.Y, a.Z)) * scale;
                var dw = b.Weight.TightSubtract(a.Weight).TightMultiply(scale);
                derivative = i == first ? slope : Union(derivative, slope);
                weightDerivative = i == first ? dw : weightDerivative.Hull(dw);
                weight = weight.Hull(b.Weight);
            }
            return TightDifference(derivative, positions * weightDerivative) / weight;
        }
    }

    private static bool HasSplineParameter(ICurve3d curve) => curve is Line3d or LineSegment3d or BSplineCurve or
        BSplineCurve2d or HomogeneousBSplineCurve or HomogeneousBSplineCurve2d or Polyline3d or HermiteCurve3d;

    private static bool IsActiveRange(ICurve3d curve, ParameterInterval range) =>
        double.IsFinite(range.Length) && curve.DomainStart <= range.Min && range.Min <= range.Max && range.Max <= curve.DomainEnd;

    private static ParameterInterval Map(ParameterInterval domain, Interval fraction, bool reversed)
    {
        var start = reversed ? domain.Max : domain.Min;
        var end = reversed ? domain.Min : domain.Max;
        var image = ((Interval)start).TightAdd(((Interval)end).TightSubtract(start).TightMultiply(fraction));
        return new(Math.Max(domain.Min, image.Low), Math.Min(domain.Max, image.High));
    }

    private static RoundedVector3d Union(RoundedVector3d a, RoundedVector3d b) =>
        new(a.X.Hull(b.X), a.Y.Hull(b.Y), a.Z.Hull(b.Z));

    internal static bool TryBoundPointDistance(Point3d first, Point3d second, out double upperBound) =>
        TryGetLength(TightDifference(new(first), new(second)), out upperBound);

    private static bool TryGetLength(RoundedVector3d value, out double upperBound)
    {
        var high = UpperNorm(value);
        upperBound = double.IsFinite(high) ? high : 0;
        return double.IsFinite(high);
    }
}
