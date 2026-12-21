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
