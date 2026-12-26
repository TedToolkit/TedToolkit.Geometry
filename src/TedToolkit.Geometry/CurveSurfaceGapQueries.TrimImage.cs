// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts trim_image_gap_bound and its endpoint-to-endpoint correspondence in query/curve_surface_gap.rs.

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    /// <summary>Bounds the Hausdorff distance between a spatial spline and the surface image of a UV spline.</summary>
    /// <param name="source">The spatial spline, continuous on the selected interval.</param>
    /// <param name="parameters">The UV spline, stored as planar coordinates or in X and Y with zero Z.</param>
    /// <param name="target">The support that lifts the UV coordinates.</param>
    /// <param name="upperBound">The certified bound in model units on success.</param>
    /// <param name="sourceInterval">The active spatial interval, or the spline's full domain.</param>
    /// <param name="trimInterval">The active UV interval, or the spline's full domain.</param>
    /// <param name="targetDomain">The rectangle containing the UV image, or the surface's active rectangle.</param>
    /// <param name="resolution">The finite nonnegative absolute scale for closing a proof piece.</param>
    /// <param name="sufficientBound">An optional finite nonnegative upper bound that may close a piece early.</param>
    /// <param name="cancellationToken">Cancels correspondence search and subdivision.</param>
    /// <returns>True when both directions are bounded over the entire intervals.</returns>
    /// <remarks>Closest points guide a continuous piecewise-linear map between the intervals. The map pairs
    /// the start of each interval and the end of each interval, including when one curve stops short of the other.
    /// Position breaks and UV coordinates outside the chosen target rectangle require a different proof.
    /// A positive sufficient bound permits fitting on a translated, quantized pair when its control perturbation
    /// is independently enclosed. Translated copies can then reuse the same certified bound.</remarks>
    /// <exception cref="ArgumentException">A spatial UV control has nonzero Z.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The target rectangle, resolution, or sufficient bound is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryBoundTrimImageGap(this BSplineCurve source, ICurve3d parameters, BSplineSurface target,
        out double upperBound, ParameterInterval? sourceInterval = null, ParameterInterval? trimInterval = null,
        Bounds2d? targetDomain = null, double resolution = 1e-7, double? sufficientBound = null,
        CancellationToken cancellationToken = default) =>
        TryBoundTrimImageGapCore(source, parameters, target, DefaultTrimImageGapMemo, out upperBound, sourceInterval,
            trimInterval, targetDomain, resolution, sufficientBound, cancellationToken: cancellationToken);

    internal static bool TryBoundTrimImageGapCore(BSplineCurve source, ICurve3d parameters, BSplineSurface target,
        TrimImageGapMemo? memo, out double upperBound, ParameterInterval? sourceInterval = null,
        ParameterInterval? trimInterval = null, Bounds2d? targetDomain = null, double resolution = 1e-7,
        double? sufficientBound = null, int? heldEditBudget = null, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(parameters);
        ArgumentNullException.ThrowIfNull(target);
        ValidateGapScale(resolution, sufficientBound);
        cancellationToken.ThrowIfCancellationRequested();
        var domain = target.ValidateActiveDomain(targetDomain, nameof(targetDomain));
        upperBound = default;
        if (ReadGapSpline(parameters) is not { } trim)
            return false;
        var s = sourceInterval ?? new(source.DomainStart, source.DomainEnd);
        var t = trimInterval ?? new(trim.DomainStart, trim.DomainEnd);
        if (!(s.Length > 0 && t.Length > 0 && ContainsGapRange(source, s) && ContainsGapRange(trim, t)) ||
            HasPositionBreak(source.Knots, source.Degree, s, source.DomainEnd))
            return false;
        var homogeneous = trim as HomogeneousBSplineCurve;
        var degree = homogeneous?.Degree ?? ((BSplineCurve)trim).Degree;
        var knots = homogeneous is not null ? homogeneous.Knots : ((BSplineCurve)trim).Knots;
        if (HasPositionBreak(knots, degree, t, trim.DomainEnd))
            return false;
        if (heldEditBudget is null && sufficientBound is double enough && TryBoundGridTrimImage(source, trim, target, s, t, domain, knots,
                resolution, enough, memo, cancellationToken, out upperBound))
            return true;
        return new LiftGapSearch(source, target, domain, trim, null, resolution, sufficientBound, cancellationToken)
            .TryBoundTrimImage(source, s, t, knots, out upperBound, heldEditBudget);
    }

    private static bool HasPositionBreak(ReadOnlySpan<double> knots, int degree, ParameterInterval interval, double domainEnd)
    {
        for (var i = degree; i + degree < knots.Length && knots[i] < domainEnd && knots[i] <= interval.Max; i++)
            if (knots[i] > interval.Min && knots[i] == knots[i + degree])
                return true;
        return false;
    }

    private sealed partial class LiftGapSearch
    {
        internal bool TryBoundTrimImage(BSplineCurve curve, ParameterInterval spatial, ParameterInterval trim,
            ReadOnlySpan<double> knots, out double upperBound, int? heldEditBudget = null)
        {
            upperBound = default;
            var sites = new SortedSet<double>();
            for (var i = 0; i <= FirstPieces; i++)
                sites.Add(trim.Evaluate(i / (double)FirstPieces));
            foreach (var knot in knots)
                if (knot > trim.Min && knot < trim.Max)
                    sites.Add(knot);
            if (sites.Count - 1 > MaxPieces)
                return false;

            var pending = new Stack<TrimImagePiece>();
            if (!TryTrimSite(trim.Min, spatial.Min, spatial.Min, spatial.Min, out var start))
                return false;
            foreach (var t in sites)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (t == trim.Min)
                    continue;
                var terminal = t == trim.Max;
                var lo = terminal ? spatial.Max : start.CurveParameter;
                var initial = spatial.Evaluate((t - trim.Min) / trim.Length);
                if (!TryTrimSite(t, lo, spatial.Max, initial, out var end))
                    return false;
                pending.Push(new(start, end, 0));
                start = end;
            }

            // keep_trim_covered limits the edited pair to 64 pieces while its endpoints
            // could still be covered. All root endpoints are known here. A split makes
            // two children and exposes their common endpoint before either is opened.
            // Once a site is past the zone, finish the proof under its regular limits.
            var enoughToKeep = sufficientBound ?? double.PositiveInfinity;
            var made = pending.Count;
            var past = heldEditBudget.HasValue && pending.Any(p => p.A.Gap > enoughToKeep || p.B.Gap > enoughToKeep);
            var best = 0d;
            var count = pending.Count;
            while (pending.TryPop(out var piece))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var certified = TryBoundTrimPiece(curve, piece, out var possible, out var correction);
                var endpoint = Math.Max(piece.A.Gap, piece.B.Gap);
                var middle = double.Lerp(piece.A.TrimParameter, piece.B.TrimParameter, .5);
                var outOfRoom = count >= MaxPieces || piece.Depth >= MaxDepth || middle <= piece.A.TrimParameter || middle >= piece.B.TrimParameter;
                var closed = certified && (possible <= best || sufficientBound is double enough && possible <= enough ||
                    correction <= Math.Max(resolution, Math.Max(1e-13, endpoint * .001)));
                if (!closed && !past && heldEditBudget is int cap && made + 2 > cap)
                    return false;
                if (closed || certified && outOfRoom)
                {
                    best = Math.Max(best, possible);
                    continue;
                }
                if (outOfRoom || !TryTrimSite(middle, piece.A.CurveParameter, piece.B.CurveParameter,
                        double.Lerp(piece.A.CurveParameter, piece.B.CurveParameter, .5), out var split))
                    return false;
                made += 2;
                if (heldEditBudget.HasValue && split.Gap > enoughToKeep)
                    past = true;
                count++;
                pending.Push(new(split, piece.B, piece.Depth + 1));
                pending.Push(new(piece.A, split, piece.Depth + 1));
            }
            upperBound = best;
            return true;

            bool TryTrimSite(double t, double floor, double ceiling, double guess, out TrimImageSite site)
            {
                site = default;
                if (!TryReadParameterJet(t, 0, SplineKnotSide.Right, out _, out var u, out var v) ||
                    !SurfaceCertification.TryReadGapSurfaceJet(target, u, v, 0, out var image))
                    return false;
                var closest = Math.Clamp(guess, floor, ceiling);
                if (floor < ceiling)
                {
                    // A drop only selects the map. The proof uses the interval-enclosed image and
                    // holds for any parameter in the bracket, including the fallback guess.
                    try
                    {
                        var uv = parameters!.Evaluate(t);
                        var point = target.Evaluate(targetDomain.U.Clamp(uv.X), targetDomain.V.Clamp(uv.Y));
                        var hits = curve.SolvePoint(point, new(SingleResult: true), new(floor, ceiling));
                        if (hits.Length != 0)
                            closest = Math.Clamp(hits[0].Parameters.Min, floor, ceiling);
                    }
                    catch (ArithmeticException)
                    {
                        // Keep the affine guess when the nearest point is unresolved.
                    }
                }
                if (!SurfaceCertification.TryReadGapCurveJet(curve, closest, 0, SplineKnotSide.Right, out var c))
                    return false;
                var gap = (c.Position - image.Position).Length().High;
                site = new(t, closest, gap);
                return double.IsFinite(gap);
            }
        }

        private bool TryBoundTrimPiece(BSplineCurve curve, TrimImagePiece piece, out double upper, out double correction)
        {
            var range = new RoundedInterval(piece.A.TrimParameter, piece.B.TrimParameter);
            var mapped = new RoundedInterval(piece.A.CurveParameter, piece.B.CurveParameter);
            var width = ((RoundedInterval)range.High).TightSubtract(range.Low);
            var rate = ((RoundedInterval)mapped.High).TightSubtract(mapped.Low).TightDivide(width);
            var end = Math.Max(piece.A.Gap, piece.B.Gap);
            correction = double.PositiveInfinity;
            if (TryReadResidual(2, out var second))
                correction = (width.Square() * second.Length() / 8).High;
            else if (TryReadResidual(1, out var first))
                correction = (width * first.Length()).High;
            upper = ((RoundedInterval)end + correction).High;
            var closingScale = Math.Max(resolution, Math.Max(1e-13, end * .001));
            if (correction > closingScale && !(sufficientBound is double enough && upper <= enough) &&
                TryReadParameterJet(range, 0, SplineKnotSide.Right, out _, out var u, out var v) &&
                TrimPiecePolynomialBound.TryBound(curve, new(mapped.Low, mapped.High), parameters!,
                    new(range.Low, range.High), target, u, v, out var composed) && composed < upper)
            {
                upper = composed;
                correction = Math.Max(0, composed - end);
            }
            // A jump in the nearest-point choice can make the parameter map steep. The
            // two position boxes also bound the residual, independently of the map's rate.
            if (correction > closingScale && TryReadResidual(0, out var points))
            {
                var box = points.Length().High;
                if (box < upper)
                {
                    upper = box;
                    correction = Math.Max(0, box - end);
                }
            }
            return double.IsFinite(upper);

            bool TryReadResidual(int order, out RoundedVector3d residual)
            {
                residual = default;
                if (!TryReadParameterJet(range, order, SplineKnotSide.Right, out var p, out var u, out var v) ||
                    !SurfaceCertification.TryReadGapSurfaceJet(target, u, v, order, out var lift) ||
                    !SurfaceCertification.TryReadGapCurveJetAcrossSpans(curve, mapped, order, out var c))
                    return false;
                if (order == 0)
                {
                    residual = c.Position - lift.Position;
                    return residual.IsFinite;
                }
                var lifted = ComposeLiftDerivative(lift, p.First.X, p.First.Y, p.Second.X, p.Second.Y, order);
                var spatial = order == 2 ? c.Second * rate.Square() : c.First * rate;
                residual = spatial - lifted;
                return residual.IsFinite;
            }
        }

        private readonly record struct TrimImageSite(double TrimParameter, double CurveParameter, double Gap);
        private readonly record struct TrimImagePiece(TrimImageSite A, TrimImageSite B, int Depth);
    }
}
