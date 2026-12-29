// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve_uv_gap_bound and curve_face_gap_bound_within in SolidCore's query/curve_surface_gap.rs.

namespace TedToolkit.Geometry;

public static partial class CurveGapQueries
{
    /// <summary>Bounds the distance from a spatial spline to the image of a supplied UV spline over the entire interval.</summary>
    /// <param name="source">The Cartesian or homogeneous spatial B-spline.</param>
    /// <param name="parameters">The paired B-spline with UV coordinates in X and Y and zero Z, or a planar B-spline.</param>
    /// <param name="target">The spline support that lifts the UV coordinates.</param>
    /// <param name="upperBound">The certified upper bound in model units on success.</param>
    /// <param name="interval">A positive-length interval in both curves, or the source's active interval.</param>
    /// <param name="resolution">The finite nonnegative absolute scale for closing a proof piece.</param>
    /// <param name="sufficientBound">An optional finite nonnegative bound that may close a piece early.</param>
    /// <param name="cancellationToken">Cancels interval subdivision.</param>
    /// <returns>True when the lift and its gap are enclosed over the whole interval.</returns>
    /// <remarks>The UV correspondence must stay inside the active surface rectangle. A tight bound may require
    /// subdivision where a surface knot makes the lift only position-continuous. At each interior position break,
    /// the bound includes the limits approached within the interval and the actual value on the right.</remarks>
    /// <exception cref="ArgumentException">The spline of parameters has a nonzero Z coordinate.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The resolution or sufficient bound is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryBoundLiftGap(this ICurve3d source, ICurve3d parameters, BSplineSurface target,
        out double upperBound, ParameterInterval? interval = null, double resolution = 1e-7, double? sufficientBound = null,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(parameters);
        ArgumentNullException.ThrowIfNull(target);
        ValidateGapScale(resolution, sufficientBound);
        cancellationToken.ThrowIfCancellationRequested();
        upperBound = default;
        if (ReadGapSpline(source) is not { } spatial || ReadGapSpline(parameters) is not { } guide)
            return false;
        var range = interval ?? new(spatial.DomainStart, spatial.DomainEnd);
        return range.Length > 0 && ContainsGapRange(spatial, range) && ContainsGapRange(guide, range) &&
            new LiftGapSearch(spatial, target, target.ActiveSurfaceBounds, guide, null, resolution, sufficientBound, cancellationToken)
                .TryBound(range, out upperBound);
    }

    // STEP asks two different questions. A piece inside "enough" can close
    // immediately. The larger limit only rejects a gap or caps the final
    // certificate when the subdivision can no longer make progress.
    internal static bool TryBoundStepLiftGap(this ICurve3d source, ICurve3d parameters, BSplineSurface target,
        out double upperBound, ParameterInterval range, double resolution, double enough, double limit)
    {
        upperBound = default;
        if (source is LineSegment3d segment)
        {
            if (!(range.Length > 0) || !ContainsGapRange(source, range) || !(limit >= enough && double.IsFinite(limit)))
                return false;
            ValidateGapScale(resolution, enough);
            // solidcore-ops/src/curve_gap.rs::GapFace::same_parameter_gap and
            // solidcore-kernel/src/curve/line.rs::segment_gap_over. The STEP line
            // is canonical on the recorded clock, so no clock conversion rounds.
            var start = segment.Start;
            var delta = segment.End.OffsetFrom(start);
            var scale = Math.Sqrt(delta.LengthSquared);
            if (!(scale > 0 && double.IsFinite(scale)))
                return false;
            var direction = delta.Divide(scale);
            var first = start.Along(direction, range.Min * scale);
            var last = start.Along(direction, range.Max * scale);
            var gamma = CertifiedGeometry.Gamma(3);
            var origin = Math.Max(Math.Abs(start.X), Math.Max(Math.Abs(start.Y), Math.Abs(start.Z)));
            var size = Math.Max(Math.Abs(direction.X), Math.Max(Math.Abs(direction.Y), Math.Abs(direction.Z)));
            var slack = 2 * Math.Max(Error(range.Min), Error(range.Max));
            if (!first.IsFinite || !last.IsFinite || !double.IsFinite(slack))
                return false;

            var chord = new BSplineCurve(1, [first, last], [range.Min, range.Min, range.Max, range.Max]);
            var close = Math.Max(0, ((RoundedInterval)enough - slack).Low);
            var over = ((RoundedInterval)limit + slack).High;
            if (!chord.TryBoundStepLiftGap(parameters, target, out var bound, range, resolution, close, over))
                return false;
            upperBound = ((RoundedInterval)bound + slack).High;
            return upperBound <= limit;

            // Both loci are affine. Twice the largest endpoint coordinate
            // error also encloses their Euclidean distance inside the span.
            double Error(double t) => gamma * (origin + Math.Abs(t * scale) * size) * (1 + gamma);
        }
        if (!(limit >= enough && double.IsFinite(limit)) || ReadGapSpline(source) is not { } spatial ||
            ReadGapSpline(parameters) is not { } guide || !(range.Length > 0) ||
            !ContainsGapRange(spatial, range) || !ContainsGapRange(guide, range))
            return false;
        ValidateGapScale(resolution, enough);
        // Keep a completed certificate stable: the next use of a shared
        // seam inherits its value. Tighten the UV box only on refusal.
        if (new LiftGapSearch(spatial, target, target.ActiveSurfaceBounds, guide, null, resolution, enough, CancellationToken.None)
            .TryBound(range, out upperBound))
            return upperBound <= limit;
        if (spatial is not BSplineCurve edge || !SkimsCarrierBreak(edge, guide, target, range))
            return false;
        return new LiftGapSearch(spatial, target, target.ActiveSurfaceBounds, guide, null, resolution, enough, CancellationToken.None,
                stepLimit: limit).TryBound(range, out upperBound);
    }

    // A retained unsplit crossing can lie on an extremely short interval
    // beside an edge knot (curve_drop_lib/p3.rs). Only this pcurve fit needs
    // the extra UV proof. Use enclosed knot values even on rational guides.
    private static bool SkimsCarrierBreak(BSplineCurve edge, ICurve3d guide, BSplineSurface target, ParameterInterval range)
    {
        const double near = SplineTrim.DefaultZoneTolerance / 10;
        foreach (var knot in edge.Knots)
        {
            if (!(range.Min < knot && knot < range.Max))
                continue;
            if (!SurfaceCertification.TryReadGapCurveJet(guide, knot, 0, SplineKnotSide.Right, out var site))
                return false;
            if (NearKnot(site.Position.X, target.KnotsU, target.DegreeU) ||
                NearKnot(site.Position.Y, target.KnotsV, target.DegreeV))
                return true;
        }
        return false;

        static bool NearKnot(RoundedInterval coordinate, ReadOnlySpan<double> knots, int degree)
        {
            for (var i = degree + 1; i < knots.Length - degree - 1; i++)
                if (coordinate.TightSubtract(knots[i]).Magnitude <= near && knots[i - 1] < knots[i] &&
                    i + degree - 1 < knots.Length - degree - 1 && knots[i + degree - 1] == knots[i])
                    return true;
            return false;
        }
    }

    internal static bool TryBoundContactLiftGap(BSplineCurve spatial, BSplineCurve guide, BSplineSurface target,
        double tolerance, CancellationToken cancellationToken, out double upperBound, out ParameterInterval? failedInterval) =>
        new LiftGapSearch(spatial, target, target.ActiveSurfaceBounds, guide, null, tolerance / 16, tolerance, cancellationToken)
            .TryBound(new(spatial.DomainStart, spatial.DomainEnd), out upperBound, out failedInterval);

    /// <summary>Encloses the pointwise distance from a spatial spline to its paired UV lift.</summary>
    /// <param name="source">The Cartesian or homogeneous spatial B-spline.</param>
    /// <param name="parameters">The paired B-spline with UV coordinates in X and Y and zero Z, or a planar B-spline.</param>
    /// <param name="target">The spline support that lifts the UV coordinates.</param>
    /// <param name="parameter">One parameter in both curves.</param>
    /// <param name="distance">The certified lower and upper bounds on success.</param>
    /// <param name="side">The spline limits to use at an interior knot.</param>
    /// <returns>True when the distance at the supplied parameter can be enclosed.</returns>
    /// <exception cref="ArgumentException">The spline of parameters has a nonzero Z coordinate.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The side is invalid.</exception>
    public static bool TryBoundLiftGapAt(this ICurve3d source, ICurve3d parameters, BSplineSurface target,
        double parameter, out ParameterInterval distance, SplineKnotSide side = SplineKnotSide.Right)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(parameters);
        ArgumentNullException.ThrowIfNull(target);
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        distance = default;
        if (ReadGapSpline(source) is not { } spatial || ReadGapSpline(parameters) is not { } guide ||
            !double.IsFinite(parameter) || parameter < spatial.DomainStart || parameter > spatial.DomainEnd ||
            parameter < guide.DomainStart || parameter > guide.DomainEnd)
            return false;
        var search = new LiftGapSearch(spatial, target, target.ActiveSurfaceBounds, guide, null, 0, null, default);
        return search.TryBoundAt(parameter, side, out distance);
    }

    /// <summary>Bounds the maximum distance from a spatial spline to a bounded spline surface.</summary>
    /// <param name="source">The Cartesian or homogeneous spatial B-spline.</param>
    /// <param name="target">The supporting spline surface.</param>
    /// <param name="upperBound">The certified upper bound in model units on success.</param>
    /// <param name="interval">A positive-length source interval, or the spline's active interval.</param>
    /// <param name="targetDomain">A target rectangle, or the active surface rectangle.</param>
    /// <param name="resolution">The finite nonnegative absolute scale for closing a proof piece.</param>
    /// <param name="sufficientBound">An optional finite nonnegative bound that may close a piece early.</param>
    /// <param name="cancellationToken">Cancels point correspondence and interval subdivision.</param>
    /// <returns>True when the whole interval has a certified upper bound.</returns>
    /// <remarks>An exact match to a clamped isoparametric boundary within the target rectangle gives zero gap.
    /// Otherwise point drops choose witnesses on the target and the proof bounds the residual on each piece.
    /// Homogeneous splines require the weight to be provably nonzero on the entire interval.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The target rectangle, resolution, or sufficient bound is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryBoundSurfaceGapTo(this ICurve3d source, BSplineSurface target, out double upperBound,
        ParameterInterval? interval = null, Bounds2d? targetDomain = null, double resolution = 1e-7,
        double? sufficientBound = null, CancellationToken cancellationToken = default) =>
        TryBoundSurfaceGapTo(source, target, null, out upperBound, interval, targetDomain, resolution, sufficientBound, cancellationToken);

    internal static bool TryBoundSurfaceGapTo(ICurve3d source, BSplineSurface target, PlanarSurface3d? plane,
        out double upperBound, ParameterInterval? interval, Bounds2d? targetDomain, double resolution, double? sufficientBound,
        CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(target);
        ValidateGapScale(resolution, sufficientBound);
        cancellationToken.ThrowIfCancellationRequested();
        var domain = target.ValidateActiveDomain(targetDomain, nameof(targetDomain));
        upperBound = default;
        if (ReadGapSpline(source) is not { } spatial)
            return false;
        var range = interval ?? new(spatial.DomainStart, spatial.DomainEnd);
        if (!(range.Length > 0 && ContainsGapRange(spatial, range)))
            return false;
        if (plane is null && spatial is BSplineCurve spline && HasExactBoundaryWitness(spline, target, domain, range, cancellationToken))
            return true;
        return new LiftGapSearch(spatial, target, domain, null, plane, resolution, sufficientBound, cancellationToken)
            .TryBound(range, out upperBound);
    }

    private static bool HasExactBoundaryWitness(BSplineCurve source, BSplineSurface target, Bounds2d window,
        ParameterInterval sourceRange, CancellationToken cancellationToken)
    {
        return MatchesAxis(fixedU: true) || MatchesAxis(fixedU: false);

        bool MatchesAxis(bool fixedU)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var varying = fixedU ? target.DomainV : target.DomainU;
            var varyingWindow = fixedU ? window.V : window.U;
            if (source.Degree != (fixedU ? target.DegreeV : target.DegreeU) ||
                source.Knots.Length != (fixedU ? target.KnotsV.Length : target.KnotsU.Length) ||
                source.DomainStart != varying.Start || source.DomainEnd != varying.End)
                return false;

            var forward = sourceRange.IsContainedBy(varyingWindow);
            // The reversed knot proof pairs against a reflection of the full varying domain.
            var reversed = varyingWindow.Min == varying.Start && varyingWindow.Max == varying.End;
            if (!forward && !reversed)
                return false;

            var fixedDomain = fixedU ? target.DomainU : target.DomainV;
            var fixedWindow = fixedU ? window.U : window.V;
            var fixedKnots = fixedU ? target.KnotsU : target.KnotsV;
            // A clamped fixed end takes the authored control row without any rational projection.
            return fixedWindow.Min == fixedDomain.Start && fixedKnots[0] == fixedDomain.Start && Matches(fixedDomain.Start) ||
                fixedWindow.Max == fixedDomain.End && fixedKnots[^1] == fixedDomain.End && Matches(fixedDomain.End);

            bool Matches(double parameter)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var section = fixedU ? target.CreateIsoCurveAtU(parameter) : target.CreateIsoCurveAtV(parameter);
                return forward && TryBoundAlignedSplineControls(source, section, out var bound) && bound == 0 ||
                    reversed && TryBoundAlignedSplineControls(source, section, out bound, new(varying.Start, varying.End)) && bound == 0;
            }
        }
    }

    private static ICurve3d? ReadGapSpline(ICurve3d curve) => curve switch
    {
        BSplineCurve or HomogeneousBSplineCurve => curve,
        BSplineCurve2d uv => uv.EmbeddedCurve,
        HomogeneousBSplineCurve2d uv => uv.EmbeddedCurve,
        _ => null,
    };

    private static bool ContainsGapRange(ICurve3d curve, ParameterInterval range) =>
        range.Min >= curve.DomainStart && range.Max <= curve.DomainEnd && double.IsFinite(range.Length);

    private static void ValidateGapScale(double resolution, double? sufficientBound)
    {
        if (!(resolution >= 0 && double.IsFinite(resolution)))
            throw new ArgumentOutOfRangeException(nameof(resolution));
        if (sufficientBound is double threshold && !(threshold >= 0 && double.IsFinite(threshold)))
            throw new ArgumentOutOfRangeException(nameof(sufficientBound));
    }

    private sealed partial class LiftGapSearch(ICurve3d source, BSplineSurface target, Bounds2d targetDomain,
        ICurve3d? parameters, PlanarSurface3d? plane, double resolution, double? sufficientBound, CancellationToken cancellationToken,
        bool usePolynomialPieces = false, double? stepLimit = null)
    {
        private const int MaxPieces = 32768;
        private const int MaxDepth = 30;
        private const int FirstPieces = 32;
        private readonly Bounds2d? _parameterHull = parameters is null ? null : ReadParameterHull(parameters);

        internal bool TryBoundAt(double parameter, SplineKnotSide side, out ParameterInterval distance)
        {
            distance = default;
            if (!TryReadSite(parameter, out var at, side: side))
                return false;
            distance = new(at.Gap.Low, at.Gap.High);
            return true;
        }

        internal bool TryBound(ParameterInterval range, out double upperBound) => TryBound(range, out upperBound, out _);

        internal bool TryBound(ParameterInterval range, out double upperBound, out ParameterInterval? failedInterval)
        {
            upperBound = default;
            failedInterval = null;
            var sites = new SortedSet<double>();
            var breaks = new HashSet<double>();
            for (var i = 0; i <= FirstPieces; i++)
                sites.Add(range.Evaluate(i / (double)FirstPieces));
            AddCurveKnots(source);
            if (parameters is not null)
                AddCurveKnots(parameters);
            if (sites.Count - 1 > MaxPieces)
                return false;

            var pending = new Stack<GapPiece>();
            var max = 0d;
            if (!TryReadSite(range.Min, out var previous))
            {
                failedInterval = new(range.Min, range.Min);
                return false;
            }
            foreach (var t in sites)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (t == range.Min)
                    continue;
                var atBreak = breaks.Contains(t);
                if (!TryReadSite(t, out var at, previous.Foot, atBreak ? SplineKnotSide.Left : SplineKnotSide.Right))
                {
                    failedInterval = new(previous.Parameter, t);
                    return false;
                }
                pending.Push(new(previous, at, 0));
                previous = at;
                if (atBreak)
                {
                    if (!TryReadSite(t, out previous, at.Foot))
                    {
                        failedInterval = new(t, t);
                        return false;
                    }
                    if (sufficientBound is { } limit && previous.Gap.High > Math.Max(max, limit))
                        failedInterval = new(t, t);
                    max = Math.Max(max, previous.Gap.High);
                }
            }

            var pieces = pending.Count;
            while (pending.TryPop(out var piece))
            {
                cancellationToken.ThrowIfCancellationRequested();
                var endpoint = Math.Max(piece.A.Gap.High, piece.B.Gap.High);
                var bound = TryBoundCorrection(piece, out var correction)
                    ? ((RoundedInterval)endpoint + correction).High : double.PositiveInfinity;
                if (usePolynomialPieces && sufficientBound is { } reach && bound > Math.Max(max, reach) &&
                    source is BSplineCurve spline && parameters is not null)
                {
                    var pieceRange = new ParameterInterval(piece.A.Parameter, piece.B.Parameter);
                    var t = new RoundedInterval(pieceRange.Min, pieceRange.Max);
                    if (TryReadParameterJet(t, 0, SplineKnotSide.Right, out _, out var u, out var v) &&
                        TrimPiecePolynomialBound.TryBound(spline, pieceRange, parameters, pieceRange, target, u, v, out var composed) &&
                        composed < bound)
                    {
                        bound = composed;
                        correction = Math.Max(0, composed - endpoint);
                    }
                }
                if (double.IsFinite(bound) && (bound <= max || sufficientBound is double enough && bound <= enough ||
                    correction <= Math.Max(resolution, Math.Max(1e-13, endpoint * .001))))
                {
                    if (sufficientBound is { } limit && bound > Math.Max(max, limit))
                        failedInterval = new(piece.A.Parameter, piece.B.Parameter);
                    max = Math.Max(max, bound);
                    continue;
                }

                var middle = double.Lerp(piece.A.Parameter, piece.B.Parameter, .5);
                var atLimit = pieces >= MaxPieces || piece.Depth >= MaxDepth ||
                    middle <= piece.A.Parameter || middle >= piece.B.Parameter;
                // curve_surface_gap.rs::bisect keeps a finite enclosure at the
                // subdivision floor. Every remaining piece still needs a proof.
                if (atLimit && stepLimit is { } cap && bound <= cap)
                {
                    max = Math.Max(max, bound);
                    continue;
                }
                if (atLimit || !TryReadSite(middle, out var at, Midpoint(piece.A.Foot, piece.B.Foot)))
                {
                    failedInterval = new(piece.A.Parameter, piece.B.Parameter);
                    return false;
                }
                pieces++;
                pending.Push(new(at, piece.B, piece.Depth + 1));
                pending.Push(new(piece.A, at, piece.Depth + 1));
            }
            upperBound = max;
            return stepLimit is null || max <= stepLimit.Value;

            void AddCurveKnots(ICurve3d curve)
            {
                if (curve is BSplineCurve spline)
                    AddKnots(spline.Knots, spline.Degree, spline.DomainEnd);
                else if (curve is HomogeneousBSplineCurve homogeneous)
                    AddKnots(homogeneous.Knots, homogeneous.Degree, homogeneous.DomainEnd);
            }

            void AddKnots(ReadOnlySpan<double> knots, int degree, double end)
            {
                for (var i = 0; i < knots.Length;)
                {
                    var knot = knots[i];
                    var next = i + 1;
                    while (next < knots.Length && knots[next] == knot)
                        next++;
                    if (range.Min < knot && knot <= range.Max)
                    {
                        sites.Add(knot);
                        if (knot < end && next - i > degree)
                            breaks.Add(knot);
                    }
                    i = next;
                }
            }
        }

        private bool TryBoundCorrection(GapPiece piece, out double correction, bool useDifferenceNets = false)
        {
            correction = default;
            var t = new RoundedInterval(piece.A.Parameter, piece.B.Parameter);
            var width = ((RoundedInterval)t.High).TightSubtract(t.Low);
            // The residual's chord lies inside the ball enclosing both ends. A second
            // derivative bounds its departure from that chord by h²/8 times its norm.
            // A position-continuous surface crease instead uses a Lipschitz bound.
            if (TryReadResidualDerivative(piece, t, width, order: 2, out var second, useDifferenceNets))
                correction = (width.Square() * second.Length() / 8).High;
            else if (TryReadResidualDerivative(piece, t, width, order: 1, out var first, useDifferenceNets))
                correction = (width * first.Length()).High;
            else
                return false;
            return double.IsFinite(correction);
        }

        private bool TryReadResidualDerivative(GapPiece piece, RoundedInterval t, RoundedInterval width, int order,
            out RoundedVector3d derivative, bool useDifferenceNets)
        {
            derivative = default;
            // A moved-edge piece can cross a smooth interpolation knot that is not
            // one of the 32 cuts. Enclose the union of its one-sided span jets.
            // A tangent jump still requires the first-order bound below.
            var enclosed = useDifferenceNets && source is BSplineCurve moved
                ? SurfaceCertification.TryReadGapCurveJetAcrossSpans(moved, t, order, out var curve)
                : SurfaceCertification.TryReadGapCurveJet(source, t, order, SplineKnotSide.Right, out curve);
            if (!enclosed)
                return false;
            RoundedInterval u, v, du, dv, ddu, ddv;
            if (parameters is null)
            {
                var a = piece.A.Foot;
                var b = piece.B.Foot;
                u = new(Math.Min(a.X, b.X), Math.Max(a.X, b.X));
                v = new(Math.Min(a.Y, b.Y), Math.Max(a.Y, b.Y));
                du = ((RoundedInterval)b.X).TightSubtract(a.X).TightDivide(width);
                dv = ((RoundedInterval)b.Y).TightSubtract(a.Y).TightDivide(width);
                ddu = ddv = default;
            }
            else
            {
                if (!TryReadParameterJet(t, order, SplineKnotSide.Right, out var w, out u, out v))
                    return false;
                (du, dv, ddu, ddv) = (w.First.X, w.First.Y, w.Second.X, w.Second.Y);
                if (stepLimit.HasValue && order == 2 &&
                    (SurfaceCertification.CrossesFirstDerivativeBreak(target.KnotsU, target.DegreeU, u) ||
                     SurfaceCertification.CrossesFirstDerivativeBreak(target.KnotsV, target.DegreeV, v)))
                {
                    // A direct interval evaluation of a very short UV spline
                    // can straddle a C0 carrier knot even on one side of it.
                    // Intersect it with the mean-value enclosure of this span
                    // before asking for a second derivative on either patch.
                    var mid = double.Lerp(t.Low, t.High, .5);
                    if (t.Low < mid && mid < t.High &&
                        SurfaceCertification.TryReadGapCurveJet(parameters, mid, 0, SplineKnotSide.Right, out var center))
                    {
                        var delta = t.TightSubtract(mid);
                        u = Intersect(u, center.Position.X + delta * du);
                        v = Intersect(v, center.Position.Y + delta * dv);
                        if (!u.IsFinite || !v.IsFinite)
                            return false;
                    }
                }
            }
            // A moved edge follows the chord between two closest-point parameters.
            // Form the polynomial derivative net before evaluating the interval, so
            // near-affine spans retain the cancellations of their control differences.
            if (!SurfaceCertification.TryReadGapSurfaceJet(target, u, v, order, out var surface, useDifferenceNets))
                return false;

            var chain = ComposeLiftDerivative(surface, du, dv, ddu, ddv, order);
            derivative = (order == 2 ? curve.Second : curve.First) - chain;
            return derivative.IsFinite;
        }

        private static RoundedInterval Intersect(RoundedInterval first, RoundedInterval second) =>
            new(Math.Max(first.Low, second.Low), Math.Min(first.High, second.High));

        private bool TryReadSite(double parameter, out GapSite site, Point2d? hint = null, SplineKnotSide side = SplineKnotSide.Right)
        {
            site = default;
            if (!SurfaceCertification.TryReadGapCurveJet(source, parameter, 0, side, out var curve))
                return false;
            Point2d foot = default;
            RoundedInterval u, v;
            if (parameters is not null)
            {
                if (!TryReadParameterJet(parameter, 0, side, out _, out u, out v))
                    return false;
            }
            else
            {
                try
                {
                    var point = source.Evaluate(parameter, side);
                    var dropped = plane is not null ? plane.TryDropPoint(point, out var drop, targetDomain) :
                        target.TryDropPoint(point, out drop, targetDomain, preferredParameters: hint);
                    if (!dropped && !hint.HasValue)
                        return false;
                    foot = targetDomain.Clamp(dropped ? drop.Parameters : hint!.Value);
                }
                catch (ArithmeticException)
                {
                    if (hint is not { } safe)
                        return false;
                    foot = targetDomain.Clamp(safe);
                }
                (u, v) = (foot.X, foot.Y);
            }

            if (!SurfaceCertification.TryReadGapSurfaceJet(target, u, v, 0, out var surface))
                return false;
            var gap = (curve.Position - surface.Position).Length();
            site = new(parameter, foot, gap);
            return gap.IsFinite;
        }

        private bool TryReadParameterJet(RoundedInterval t, int order, SplineKnotSide side, out SurfaceCertification.GapCurveJet jet,
            out RoundedInterval u, out RoundedInterval v)
        {
            u = v = default;
            return SurfaceCertification.TryReadGapCurveJet(parameters!, t, order, side, out jet) &&
                ReadAxis(jet.Position.X, _parameterHull?.U, targetDomain.U, out u) &&
                ReadAxis(jet.Position.Y, _parameterHull?.V, targetDomain.V, out v);

            static bool ReadAxis(RoundedInterval computed, ParameterInterval? hull, ParameterInterval domain, out RoundedInterval axis)
            {
                // A common strict weight sign makes the control hull a second independent enclosure.
                axis = hull is { } span ? new(Math.Max(computed.Low, span.Min), Math.Min(computed.High, span.Max)) : computed;
                return axis.IsFinite && axis.Low >= domain.Min && axis.High <= domain.Max;
            }
        }

        private static Bounds2d? ReadParameterHull(ICurve3d curve)
        {
            var hull = Bounds2d.Empty;
            if (curve is BSplineCurve spline)
            {
                foreach (var point in spline.ControlPoints)
                {
                    CheckPlane(point.Z);
                    hull = hull.Include(new(point.X, point.Y));
                }
                return hull;
            }
            var controls = ((HomogeneousBSplineCurve)curve).ControlPoints;
            var sign = Math.Sign(controls[0].Weight);
            var hasHull = sign != 0;
            foreach (var control in controls)
            {
                CheckPlane(control.Numerator.Z);
                hasHull &= Math.Sign(control.Weight) == sign;
                if (!hasHull)
                    continue;
                var x = ((RoundedInterval)control.Numerator.X).TightDivide(control.Weight);
                var y = ((RoundedInterval)control.Numerator.Y).TightDivide(control.Weight);
                hasHull = x.IsFinite && y.IsFinite;
                if (hasHull)
                    hull = hull.Include(new(x.Low, y.Low)).Include(new(x.High, y.High));
            }
            return hasHull ? hull : null;

            static void CheckPlane(double z)
            {
                if (z != 0)
                    throw new ArgumentException("The UV control points must have zero Z coordinates.", "parameters");
            }
        }

        private static Point2d Midpoint(Point2d a, Point2d b) => new(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5));

        private static RoundedVector3d ComposeLiftDerivative(SurfaceCertification.GapSurfaceJet surface,
            RoundedInterval du, RoundedInterval dv, RoundedInterval ddu, RoundedInterval ddv, int order) => order == 2
            ? surface.UU * du.Square() + surface.UV * (2 * du * dv) + surface.VV * dv.Square() + surface.U * ddu + surface.V * ddv
            : surface.U * du + surface.V * dv;

        private readonly record struct GapSite(double Parameter, Point2d Foot, RoundedInterval Gap);

        private readonly record struct GapPiece(GapSite A, GapSite B, int Depth);
    }
}
