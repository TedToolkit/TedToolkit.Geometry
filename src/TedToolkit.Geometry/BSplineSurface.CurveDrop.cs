// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmSurface::DropCurve, SmSurface::DropAndTrimCurve, and SmSurfaceDropCurve in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls which closest starting points seed a curve projection.</summary>
public enum SurfaceCurveDropBranchSelection
{
    /// <summary>Traces one closest branch and can retain both UV representatives along a closed seam.</summary>
    Closest,

    /// <summary>Traces distinct branches whose starting distances are equivalent within the point-solve tolerance.</summary>
    AllClosest,
}

/// <summary>A continuous normal projection of a spatial curve onto a bounded surface.</summary>
/// <param name="Trace">The UV spline and its mapped model-space curve, in the original source parameterization.</param>
/// <param name="MaximumSampledDistance">The largest observed source-to-surface distance at the traced projection samples.</param>
/// <param name="MaximumSampledDeviation">The largest sampled distance from a source point to the fitted trace's corresponding surface normal line.</param>
public readonly record struct SurfaceCurveDrop(CurveOnSurface Trace, double MaximumSampledDistance, double MaximumSampledDeviation);

public sealed partial class BSplineSurface
{
    /// <summary>Traces an orthogonal projection over an entire curve interval in a UV rectangle.</summary>
    /// <param name="curve">The source spatial curve.</param>
    /// <param name="tolerance">The positive, finite model-space tolerance for the sampled normal-line deviation.</param>
    /// <param name="interval">A positive-length subinterval of the source, or null for its natural interval.</param>
    /// <param name="surfaceDomain">The positive-area search rectangle, or null for the active surface domain.</param>
    /// <param name="keepDistant">Whether to retain distant traces when several full-interval projections are found. A single trace is retained regardless.</param>
    /// <returns>The fitted projections spanning the requested interval.</returns>
    /// <remarks>
    /// The search follows the initially selected regular branch and can return both UV representations of a closed seam.
    /// It can retain a constrained point on the rectangle boundary when its normal-line deviation fits the tolerance.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, interval, or rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A detected branch could not be fitted within the tolerance in finite precision.</exception>
    public SurfaceCurveDrop[] DropCurve(ICurve3d curve, double tolerance, ParameterInterval? interval = null,
        Bounds2d? surfaceDomain = null, bool keepDistant = true) =>
        DropCurve(curve, SurfaceCurveDropBranchSelection.Closest, tolerance, interval, surfaceDomain, keepDistant);

    /// <summary>Traces full-interval projections with the requested closest-branch selection.</summary>
    /// <param name="curve">The source spatial curve.</param>
    /// <param name="branchSelection">Whether to select one closest starting branch or all equivalent closest branches.</param>
    /// <param name="tolerance">The positive, finite model-space tolerance for the sampled normal-line deviation.</param>
    /// <param name="interval">A positive-length subinterval of the source, or null for its natural interval.</param>
    /// <param name="surfaceDomain">The positive-area search rectangle, or null for the active surface domain.</param>
    /// <param name="keepDistant">Whether to retain distant traces when several full-interval projections are found. A single trace is retained regardless.</param>
    /// <returns>The fitted projections spanning the requested interval.</returns>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The branch selection, tolerance, interval, or rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A detected branch could not be fitted within the tolerance in finite precision.</exception>
    public SurfaceCurveDrop[] DropCurve(ICurve3d curve, SurfaceCurveDropBranchSelection branchSelection, double tolerance,
        ParameterInterval? interval = null, Bounds2d? surfaceDomain = null, bool keepDistant = true) =>
        DropCurve(curve, branchSelection, tolerance, interval, surfaceDomain, keepDistant, CancellationToken.None);

    internal SurfaceCurveDrop[] DropCurve(ICurve3d curve, SurfaceCurveDropBranchSelection branchSelection, double tolerance,
        ParameterInterval? interval, Bounds2d? surfaceDomain, bool keepDistant, CancellationToken cancellationToken,
        double shortKnotSpanLimit = 0)
    {
        var (range, bounds) = ValidateCurveDrop(curve, tolerance, interval, surfaceDomain);
        var traces = new CurveDropTrace(this, curve, tolerance, bounds, trim: false, cancellationToken,
            shortKnotSpanLimit: shortKnotSpanLimit).Run(range, branchSelection);
        var full = Array.FindAll(traces, trace => trace.Trace.DomainStart == range.Min && trace.Trace.DomainEnd == range.Max);
        return keepDistant || full.Length <= 1 ||
            Array.TrueForAll(full, trace => trace.MaximumSampledDistance <= tolerance && trace.MaximumSampledDeviation <= tolerance)
            ? full : Array.FindAll(full, trace => trace.MaximumSampledDistance < tolerance);
    }

    /// <summary>Traces and clips orthogonal curve projections to a UV rectangle.</summary>
    /// <param name="curve">The source spatial curve.</param>
    /// <param name="tolerance">The positive, finite model-space tolerance for the sampled normal-line deviation.</param>
    /// <param name="interval">A positive-length subinterval of the source, or null for its natural interval.</param>
    /// <param name="surfaceDomain">The positive-area search rectangle, or null for the active surface domain.</param>
    /// <param name="keepDistant">Whether to keep pieces whose sampled drop distance exceeds the tolerance.</param>
    /// <returns>The nonempty traces in increasing source parameter order.</returns>
    /// <remarks>The search continues each selected regular branch and uses isolated boundary crossings to split traces.</remarks>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, interval, or rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A detected branch could not be fitted within the tolerance in finite precision.</exception>
    public SurfaceCurveDrop[] DropAndTrimCurve(ICurve3d curve, double tolerance, ParameterInterval? interval = null,
        Bounds2d? surfaceDomain = null, bool keepDistant = true) =>
        DropAndTrimCurve(curve, SurfaceCurveDropBranchSelection.Closest, tolerance, interval, surfaceDomain, keepDistant);

    /// <summary>Traces and clips projections with the requested closest-branch selection.</summary>
    /// <param name="curve">The source spatial curve.</param>
    /// <param name="branchSelection">Whether to start with one closest branch or all equivalent closest branches.</param>
    /// <param name="tolerance">The positive, finite model-space tolerance for the sampled normal-line deviation.</param>
    /// <param name="interval">A positive-length subinterval of the source, or null for its natural interval.</param>
    /// <param name="surfaceDomain">The positive-area search rectangle, or null for the active surface domain.</param>
    /// <param name="keepDistant">Whether to keep pieces whose sampled drop distance exceeds the tolerance.</param>
    /// <returns>The nonempty traces in increasing source parameter order.</returns>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The branch selection, tolerance, interval, or rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A detected branch could not be fitted within the tolerance in finite precision.</exception>
    public SurfaceCurveDrop[] DropAndTrimCurve(ICurve3d curve, SurfaceCurveDropBranchSelection branchSelection, double tolerance,
        ParameterInterval? interval = null, Bounds2d? surfaceDomain = null, bool keepDistant = true) =>
        DropAndTrimCurve(curve, branchSelection, tolerance, interval, surfaceDomain, keepDistant, curveIsOnSurface: false);

    /// <summary>Traces and clips projections with an explicit on-surface assumption for singular boundary starts.</summary>
    /// <param name="curve">The source spatial curve.</param>
    /// <param name="branchSelection">Whether to start with one closest branch or all equivalent closest branches.</param>
    /// <param name="tolerance">The positive, finite model-space tolerance for the sampled normal-line deviation and singular step-off distance.</param>
    /// <param name="interval">A positive-length subinterval of the source, or null for its natural interval.</param>
    /// <param name="surfaceDomain">The positive-area search rectangle, or null for the active surface domain.</param>
    /// <param name="keepDistant">Whether to keep pieces whose sampled drop distance exceeds the tolerance.</param>
    /// <param name="curveIsOnSurface">Whether the caller expects the source on the target surface and requests
    /// a bounded departure at detected singular boundary starts.</param>
    /// <param name="cancellationToken">The token that cancels tracing and the singular step-off search.</param>
    /// <returns>The nonempty traces in increasing source parameter order.</returns>
    /// <exception cref="ArgumentNullException">The source curve is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The branch selection, tolerance, interval, or rectangle is invalid.</exception>
    /// <exception cref="ArithmeticException">A detected branch could not be fitted or its bounded singular departure could not be determined.</exception>
    /// <exception cref="OperationCanceledException">The caller requested cancellation.</exception>
    public SurfaceCurveDrop[] DropAndTrimCurve(ICurve3d curve, SurfaceCurveDropBranchSelection branchSelection, double tolerance,
        ParameterInterval? interval, Bounds2d? surfaceDomain, bool keepDistant, bool curveIsOnSurface,
        CancellationToken cancellationToken = default)
    {
        var (range, bounds) = ValidateCurveDrop(curve, tolerance, interval, surfaceDomain);
        if (TryDropNativePublicClipped(curve, branchSelection, tolerance, range, bounds, keepDistant, curveIsOnSurface,
                cancellationToken, out var clipped))
            return clipped;
        var traces = new CurveDropTrace(this, curve, tolerance, bounds, trim: true, cancellationToken, curveIsOnSurface)
            .Run(range, branchSelection);
        return keepDistant ? traces : Array.FindAll(traces, trace => trace.MaximumSampledDistance <= tolerance);
    }

    private (ParameterInterval Range, Bounds2d Bounds) ValidateCurveDrop(ICurve3d curve, double tolerance,
        ParameterInterval? interval, Bounds2d? surfaceDomain)
    {
        ArgumentNullException.ThrowIfNull(curve);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var range = interval ?? new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (!(curve.DomainStart <= range.Min && range.Min < range.Max && range.Max <= curve.DomainEnd &&
              double.IsFinite(range.Length)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var bounds = ValidateActiveDomain(surfaceDomain, nameof(surfaceDomain));
        if (!(bounds.Width > 0 && bounds.Height > 0 && double.IsFinite(bounds.Width) && double.IsFinite(bounds.Height)))
            throw new ArgumentOutOfRangeException(nameof(surfaceDomain));
        return (range, bounds);
    }

    private sealed partial class CurveDropTrace(BSplineSurface surface, ICurve3d curve, double tolerance,
        Bounds2d bounds, bool trim, CancellationToken cancellationToken = default, bool curveIsOnSurface = false,
        double shortKnotSpanLimit = 0)
    {
        private bool? _closedU;
        private bool? _closedV;

        private readonly record struct Sample(double Parameter, Point2d Uv, Vector2d Rate, double Distance,
            double Deviation, bool Accepted);
        private readonly record struct Cubic(Sample Start, Sample End, Point3d First, Point3d Second);
        private readonly record struct PoleBoundary(SurfaceBoundarySides Side, Point3d Point, int Order,
            BSplineCurve? LeadingRow, BSplineCurve? FanEdge, BSplineSurface? ControlHull = null);
        private readonly record struct PoleContact(PoleBoundary Boundary, double? Representative = null);
        private readonly record struct BoundaryPartition(Dictionary<double, List<Point2d>> Crossings,
            Dictionary<double, List<PoleContact>> Poles, PoleBoundary? ConstantPole, bool Isolated);

        public SurfaceCurveDrop[] Run(ParameterInterval range, SurfaceCurveDropBranchSelection branchSelection)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (branchSelection is not (SurfaceCurveDropBranchSelection.Closest or SurfaceCurveDropBranchSelection.AllClosest))
                throw new ArgumentOutOfRangeException(nameof(branchSelection));
            var cuts = new List<double> { range.Min };
            var spline = curve as BSplineCurve;
            if (spline is not null)
                foreach (var knot in spline.Knots)
                    if (knot > cuts[^1] && knot < range.Max)
                        cuts.Add(knot);
            cuts.Add(range.Max);
            if (branchSelection == SurfaceCurveDropBranchSelection.Closest)
                return TraceClosest(range, cuts, spline);

            var boundary = ReadBoundaryCrossings(range, cuts);
            if (!trim && boundary.ConstantPole is { } constant)
                return [BuildCollapsedPoleTrace(constant, range)];

            var seeds = ReadInitialDropSeeds(range, cuts, boundary);
            if (seeds.Length == 0)
                return OrderTraces(Trace(cuts, boundary, null));

            var results = new List<SurfaceCurveDrop>();
            foreach (var seed in seeds)
            {
                if (results.Exists(trace => trace.Trace.DomainStart == range.Min && trace.Trace.DomainEnd == range.Max &&
                    SameParameters(trace.Trace.EvaluateUv(range.Min), seed)))
                    continue;
                foreach (var trace in Trace(cuts, boundary, seed))
                {
                    var start = trace.Trace.DomainStart;
                    var end = trace.Trace.DomainEnd;
                    if (!results.Exists(other => other.Trace.DomainStart == start && other.Trace.DomainEnd == end &&
                        SameParameters(other.Trace.EvaluateUv(start), trace.Trace.EvaluateUv(start)) &&
                        SameParameters(other.Trace.EvaluateUv(end), trace.Trace.EvaluateUv(end))))
                        results.Add(trace);
                }
            }
            return OrderTraces(results);
        }

        private SurfaceCurveDrop[] TraceClosest(ParameterInterval range, List<double> cuts, BSplineCurve? spline)
        {
            List<SurfaceCurveDrop> traces;
            try
            {
                var boundary = ReadBoundaryCrossings(range, cuts);
                if (!trim && boundary.ConstantPole is { } constant)
                    return [BuildCollapsedPoleTrace(constant, range)];
                traces = Trace(cuts, boundary, null);
            }
            catch (ArithmeticException)
            {
                if (!trim && spline is not null && TryTraceWholeSeam(range, spline) is { } seam)
                    return OrderTraces(seam);
                throw;
            }

            if (!trim && spline is not null && !traces.Exists(part =>
                    part.Trace.DomainStart == range.Min && part.Trace.DomainEnd == range.Max) &&
                TryTraceWholeSeam(range, spline) is { } wholeSeam)
                return OrderTraces(wholeSeam);
            return OrderTraces(traces);
        }

        private Point2d[] ReadInitialDropSeeds(ParameterInterval range, List<double> cuts, BoundaryPartition boundary)
        {
            if (_higherOrderPoles.Count == 0)
                return ReadClosestStartParameters(curve.Evaluate(range.Min));

            var index = 0;
            while (trim && !curveIsOnSurface && index + 1 < cuts.Count &&
                   boundary.Poles.TryGetValue(cuts[index + 1], out var ending) &&
                   IsBeyondPole(new(cuts[index], cuts[index + 1]), ending))
                index++;
            if (index + 1 == cuts.Count)
                return [];
            var start = cuts[index];
            if (!boundary.Poles.ContainsKey(start))
                return ReadClosestStartParameters(curve.Evaluate(start));

            // The pole's angular parameter is collapsed at the start. Find
            // outgoing seeds on the adjoining interval before tracing back.
            var end = cuts[index + 1];
            try
            {
                return ReadClosestStartParameters(curve.Evaluate(double.Lerp(start, end, 1d / 64)));
            }
            catch (ArithmeticException)
            {
                // Use a better-conditioned sample when the nearest point is
                // still too close to the collapsed side for global enumeration.
                return ReadClosestStartParameters(curve.Evaluate(double.Lerp(start, end, 1d / 8)));
            }
        }

        private bool SameParameters(Point2d first, Point2d second) =>
            Math.Abs(first.X - second.X) <= bounds.Width * 1e-9 &&
            Math.Abs(first.Y - second.Y) <= bounds.Height * 1e-9;

        private static SurfaceCurveDrop[] OrderTraces(List<SurfaceCurveDrop> traces) =>
            traces.OrderBy(result => result.Trace.DomainStart)
                .ThenBy(result => result.Trace.ParameterCurve.ControlPoints[0].X)
                .ThenBy(result => result.Trace.ParameterCurve.ControlPoints[0].Y).ToArray();

        private List<SurfaceCurveDrop> Trace(List<double> cuts, BoundaryPartition boundary, Point2d? initialSeed,
            Vector2d? wholeSeamUvTolerance = null)
        {
            var spline = curve as BSplineCurve;
            var output = new List<SurfaceCurveDrop>();
            var pieces = new List<Cubic>();
            var maximumDistance = 0d;
            var maximumDeviation = 0d;
            var seed = initialSeed;
            var continueSelectedBranch = initialSeed is not null;
            var requireLocal = false;
            for (var span = 1; span < cuts.Count; span++)
            {
                var start = cuts[span - 1];
                var end = cuts[span];
                requireLocal = false;
                if (span > 1 && spline?.HasPointQueryBreak(start) == true)
                {
                    Flush();
                    seed = null;
                }

                boundary.Crossings.TryGetValue(start, out var atStart);
                boundary.Crossings.TryGetValue(end, out var atEnd);
                boundary.Poles.TryGetValue(start, out var startingPoles);
                boundary.Poles.TryGetValue(end, out var endingPoles);
                Point2d? singularDeparture = null;
                if (curveIsOnSurface && boundary.ConstantPole is null &&
                    startingPoles?.Exists(contact => contact.Representative is null) == true)
                {
                    singularDeparture = ReadBoundedSingularStart(new(start, end), seed);
                    if (singularDeparture is null)
                    {
                        // The distance proof excludes all starts at the departure station. An unbounded
                        // interior sample could start that distant branch again before the next cut.
                        Flush();
                        seed = null;
                        continue;
                    }
                }
                if (singularDeparture is null &&
                    ((startingPoles is not null && IsBeyondPole(new(start, end), startingPoles)) ||
                     (endingPoles is not null && IsBeyondPole(new(start, end), endingPoles))))
                {
                    Flush();
                    seed = null;
                    continue;
                }
                var previous = startingPoles is null ? Project(start, SplineKnotSide.Right, seed) : default;
                if (atStart is not null || atEnd is not null || startingPoles is not null || endingPoles is not null)
                {
                    // A boundary crossing on another sheet can partition the source while
                    // the incoming projection remains regular in the interior.
                    var staysInterior = previous.Accepted && !IsOnRectangleBoundary(previous.Uv);
                    if (trim && staysInterior && pieces.Count != 0 && atStart is not null)
                    {
                        if (continueSelectedBranch && FindEnteringBoundaryBranch(previous, atStart) is { } entering)
                        {
                            Flush();
                            previous = entering;
                            seed = entering.Uv;
                        }
                        else if (!continueSelectedBranch && HasTransverseSpatialContact(start, atStart))
                            Flush();
                    }
                    requireLocal = continueSelectedBranch && previous.Accepted && atStart is not null &&
                        LeavesRectangle(previous) && !IsOnClosedSeam(previous.Uv);
                    if (trim && requireLocal)
                    {
                        Flush();
                        seed = null;
                        continue;
                    }

                    var hasAnchor = staysInterior || requireLocal ||
                        continueSelectedBranch && previous.Accepted && EntersRectangle(previous);
                    var parameter = double.Lerp(start, end, .5);
                    Sample midpoint;
                    try
                    {
                        midpoint = Project(parameter, SplineKnotSide.Right,
                            singularDeparture ?? (hasAnchor ? previous.Uv : null), requireLocal);
                    }
                    catch (ArithmeticException) when (trim && !hasAnchor && atStart is not null && atEnd is not null)
                    {
                        if (!TryContinueBetweenCrossings(previous, atStart, end, atEnd, parameter, out midpoint))
                            throw;
                    }
                    if (requireLocal && !midpoint.Accepted)
                        break;
                    if (midpoint.Accepted)
                    {
                        if (!hasAnchor && (atStart is not null || startingPoles is not null || seed is null))
                        {
                            seed = midpoint.Uv;
                            if (startingPoles is null)
                                previous = Project(start, SplineKnotSide.Right, seed);
                        }
                    }
                    else if (boundary.Isolated)
                    {
                        // The adjacent open interval has no boundary roots. An isolated
                        // boundary contact at either endpoint alone yields no trace.
                        Flush();
                        seed = null;
                        continue;
                    }
                }
                if (startingPoles is not null)
                    previous = ResolvePole(start, SplineKnotSide.Right, end, startingPoles, seed, singularDeparture);
                if (atStart is not null && startingPoles is null)
                    previous = SnapToBoundaryCrossing(previous, SplineKnotSide.Right, atStart, seed ?? previous.Uv);
                else if (seed is null && previous.Accepted && IsOnClosedSeam(previous.Uv))
                    previous = SelectStartingSeamSide(previous, end);
                var count = spline is not null ? Math.Max(4, spline.Degree) : 32;
                for (var i = 1; i <= count; i++)
                {
                    var parameter = double.Lerp(start, end, (double)i / count);
                    if (parameter <= previous.Parameter)
                        continue;
                    var side = parameter == end ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var current = parameter == end && endingPoles is not null
                        ? ResolvePole(parameter, side, previous.Parameter, endingPoles, previous.Uv)
                        : Project(parameter, side, previous.Uv, requireLocal);
                    if (parameter == end && atEnd is not null && endingPoles is null)
                        current = SnapToBoundaryCrossing(current, side, atEnd, previous.Uv);
                    if (previous.Accepted && current.Accepted)
                        Append(previous, current, 0);
                    else if (previous.Accepted)
                    {
                        Append(previous, FindBoundary(previous, current, requireLocal), 0);
                        Flush();
                    }
                    else if (current.Accepted)
                        Append(FindBoundary(current, previous, requireLocal), current, 0);
                    previous = current;
                }
                seed = previous.Uv;
            }
            Flush();
            return output;

            void Append(Sample start, Sample end, int depth)
            {
                if (end.Parameter <= start.Parameter)
                    return;
                var first = ReadKnotLimit(start, end.Uv, SplineKnotSide.Right);
                end = ReadKnotLimit(end, start.Uv, SplineKnotSide.Left);
                start = first;
                if (pieces.Count != 0 && depth == 0 &&
                    (pieces[^1].End.Parameter != start.Parameter || pieces[^1].End.Uv != start.Uv))
                {
                    // Adjacent spline spans may arrive at the same projected point with separate one-sided solves.
                    var last = pieces[^1].End;
                    if (last.Parameter != start.Parameter ||
                        Math.Abs(last.Uv.X - start.Uv.X) > bounds.Width * 1e-6 ||
                        Math.Abs(last.Uv.Y - start.Uv.Y) > bounds.Height * 1e-6 ||
                        SurfaceSeparation(last.Uv, start.Uv) > tolerance / 16)
                        Flush();
                    else
                        start = start with
                        {
                            Uv = last.Uv,
                            Deviation = ReadDeviation(curve.Evaluate(start.Parameter), last.Uv),
                        };
                }

                var width = end.Parameter - start.Parameter;
                var shortUnsplitCrossing = false;
                if (depth < 32 && FindDropKnotCrossing(start, end, requireLocal) is { } crossing)
                {
                    if (!CrossingLeavesSliver(start.Uv, end.Uv, crossing.Arriving.Uv))
                    {
                        Append(start, crossing.Arriving, depth + 1);
                        Append(crossing.Leaving, end, depth + 1);
                        return;
                    }

                    // p3.rs tests the unsplit Hermite span with the requested
                    // accuracy and permits short spans that do not cross a seam.
                    // Here even the short span must meet all three gap checks.
                    shortUnsplitCrossing = width < (cuts[^1] - cuts[0]) / 8000 &&
                        !(Math.Abs(end.Uv.X - start.Uv.X) > bounds.Width / 2 && IsClosed(true)) &&
                        !(Math.Abs(end.Uv.Y - start.Uv.Y) > bounds.Height / 2 && IsClosed(false));
                }

                if (wholeSeamUvTolerance is { } uvTolerance)
                    FixSeamBoundaryTangents(ref start, ref end, uvTolerance);
                var a = ToPoint(start.Uv);
                var d = ToPoint(end.Uv);
                var firstControl = new Point2d(start.Uv.X + width / 3 * start.Rate.X, start.Uv.Y + width / 3 * start.Rate.Y);
                var secondControl = new Point2d(end.Uv.X - width / 3 * end.Rate.X, end.Uv.Y - width / 3 * end.Rate.Y);
                var b = ToPoint(wholeSeamUvTolerance is null ? Clamp(firstControl) : firstControl);
                var c = ToPoint(wholeSeamUvTolerance is null ? Clamp(secondControl) : secondControl);
                var deviation = Math.Max(start.Deviation, end.Deviation);
                var distance = Math.Max(start.Distance, end.Distance);
                var fitTolerance = tolerance / 4;
                var acceptable = deviation <= (trim ? fitTolerance : tolerance);
                if (wholeSeamUvTolerance is not null)
                {
                    var startGood = ReadSeamNormal(start.Parameter, start.Uv, SplineKnotSide.Right, out var firstDistance, out var firstDeviation);
                    var endGood = ReadSeamNormal(end.Parameter, end.Uv, SplineKnotSide.Left, out var lastDistance, out var lastDeviation);
                    acceptable = startGood && endGood;
                    distance = Math.Max(firstDistance, lastDistance);
                    deviation = Math.Max(firstDeviation, lastDeviation);
                }
                // Imported STEP trims can retain a short Hermite span past the
                // fit target only when the reader can cover its actual lift gap.
                var spanTolerance = shortUnsplitCrossing ? Math.Max(tolerance, shortKnotSpanLimit) : fitTolerance;
                Sample midpoint = default;
                for (var i = 1; i <= 3; i++)
                {
                    var fraction = i / 4d;
                    var parameter = double.Lerp(start.Parameter, end.Parameter, fraction);
                    var uv = EvaluateCubicUv(a, b, c, d, fraction, clamp: wholeSeamUvTolerance is null);
                    if (wholeSeamUvTolerance is not null)
                    {
                        acceptable &= ReadSeamNormal(parameter, uv, SplineKnotSide.Right, out var normalDistance, out var normalDeviation);
                        distance = Math.Max(distance, normalDistance);
                        deviation = Math.Max(deviation, normalDeviation);
                        continue;
                    }

                    var target = curve.Evaluate(parameter);
                    var observed = Project(parameter, SplineKnotSide.Right, uv, requireLocal);
                    if (i == 2)
                        midpoint = observed;
                    var residual = ReadDeviation(target, uv);
                    // A toleranced boundary drop can have a residual even at the constrained closest point.
                    var residualLimit = trim || spanTolerance > tolerance ? spanTolerance :
                        Math.Min(tolerance, observed.Deviation + spanTolerance);
                    acceptable &= observed.Accepted && SurfaceSeparation(uv, observed.Uv) <= spanTolerance &&
                        residual <= residualLimit;
                    distance = Math.Max(distance, observed.Distance);
                    deviation = Math.Max(deviation, residual);
                }
                if (acceptable)
                {
                    pieces.Add(new(start, end, b, c));
                    maximumDistance = Math.Max(maximumDistance, distance);
                    maximumDeviation = Math.Max(maximumDeviation, deviation);
                    return;
                }
                if (wholeSeamUvTolerance is not null)
                    midpoint = Project(double.Lerp(start.Parameter, end.Parameter, .5), SplineKnotSide.Right, start.Uv, requireLocal);
                if (depth == 32 || midpoint.Parameter <= start.Parameter || midpoint.Parameter >= end.Parameter)
                    throw new ArithmeticException("The surface curve projection cannot be fitted within the tolerance.");
                if (midpoint.Accepted)
                {
                    Append(start, midpoint, depth + 1);
                    Append(midpoint, end, depth + 1);
                }
                else
                {
                    Append(start, FindBoundary(start, midpoint, requireLocal), depth + 1);
                    Flush();
                    Append(FindBoundary(end, midpoint, requireLocal), end, depth + 1);
                }
            }

            void Flush()
            {
                if (pieces.Count == 0)
                    return;
                var lineDeviation = 0d;
                var isoLine = wholeSeamUvTolerance is null ? TryBuildIsoparametricLine(pieces, out lineDeviation) : null;
                var uv = isoLine ?? BuildCubicSpline();
                var deviation = isoLine is null ? maximumDeviation : lineDeviation;
                var trace = new CurveOnSurface(surface, uv, bounds);
                if (wholeSeamUvTolerance is not null)
                {
                    // SolidCore uv_curve_gap remeasures the published spline at 20 normal-drop stations.
                    var span = new ParameterInterval(trace.DomainStart, trace.DomainEnd);
                    var gap = trace.EstimateMaximumDeviationTo(curve, span, span,
                        new(SampleCount: 20, DistanceTolerance: tolerance));
                    maximumDistance = Math.Max(maximumDistance, Math.Abs(gap.NormalWitness.SignedNormalDistance));
                    deviation = Math.Max(deviation, gap.LateralWitness.LateralDeviation);
                }
                output.Add(new(trace, maximumDistance, deviation));
                if (wholeSeamUvTolerance is null)
                {
                    if (TryGetOppositeSeamTrace(uv, pieces, alongU: true) is { } oppositeU)
                        output.Add(oppositeU);
                    if (TryGetOppositeSeamTrace(uv, pieces, alongU: false) is { } oppositeV)
                        output.Add(oppositeV);
                }
                pieces.Clear();
                maximumDistance = maximumDeviation = 0;
            }

            BSplineCurve BuildCubicSpline()
            {
                var control = new Point3d[checked(3 * pieces.Count + 1)];
                var knots = new double[control.Length + 4];
                control[0] = ToPoint(pieces[0].Start.Uv);
                knots.AsSpan(0, 4).Fill(pieces[0].Start.Parameter);
                for (var i = 0; i < pieces.Count; i++)
                {
                    var piece = pieces[i];
                    control[3 * i + 1] = piece.First;
                    control[3 * i + 2] = piece.Second;
                    control[3 * i + 3] = ToPoint(piece.End.Uv);
                    knots.AsSpan(3 * i + 4, 3).Fill(piece.End.Parameter);
                }
                knots[^1] = pieces[^1].End.Parameter;
                var boundaryChanged = false;
                if (pieces.Count > 1 && CanMoveBoundaryControls(control))
                {
                    var (u, v) = surface.EstimateDerivativeLengths();
                    var uvTolerance = new Vector2d(tolerance / (u + 1), tolerance / (v + 1));
                    var breaks = new double[pieces.Count + 1];
                    breaks[0] = pieces[0].Start.Parameter;
                    for (var i = 0; i < pieces.Count; i++)
                        breaks[i + 1] = pieces[i].End.Parameter;
                    // The fitter measures the clamped Hermite controls. Certify any additional
                    // displacement from that measured polygon before publishing the repaired trace.
                    var repair = new SurfaceDropBoundaryRepair(surface, bounds, cancellationToken);
                    var fitLimit = trim ? tolerance / 4 : tolerance;
                    if (repair.TryRepair(control, breaks, uvTolerance, fitLimit - maximumDeviation, out var repaired, out var spent))
                    {
                        boundaryChanged = !control.AsSpan().SequenceEqual(repaired);
                        control = repaired;
                        if (spent > 0)
                            maximumDeviation = Math.BitIncrement(maximumDeviation + spent);
                    }
                }
                if (!boundaryChanged && pieces.Count > 1 && TryRemoveTerminalSlivers(control) is { } stretched)
                    return stretched;
                return BSplineCurve.FromControlNet(3, control, knots);
            }

            BSplineCurve? TryRemoveTerminalSlivers(ReadOnlySpan<Point3d> control)
            {
                var first = 0;
                var last = pieces.Count - 1;
                var minimum = pieces[0].Start.Parameter;
                var maximum = pieces[last].End.Parameter;
                var leading = new ParameterInterval(pieces[1].Start.Parameter, pieces[1].End.Parameter);
                if (TryAbsorb(0, 1, leading, new(minimum, leading.Max), control))
                    first++;
                if (last > first)
                {
                    var neighbor = last - 1;
                    var from = neighbor == first ? minimum : pieces[neighbor].Start.Parameter;
                    if (TryAbsorb(last, neighbor, new(from, pieces[neighbor].End.Parameter), new(from, maximum), control))
                        last--;
                }
                if (first == 0 && last == pieces.Count - 1)
                    return null;

                var rangeKnots = new double[3 * (last - first + 1) + 5];
                rangeKnots.AsSpan(0, 4).Fill(minimum);
                for (var i = first; i < last; i++)
                    rangeKnots.AsSpan(3 * (i - first) + 4, 3).Fill(pieces[i].End.Parameter);
                rangeKnots.AsSpan(rangeKnots.Length - 4).Fill(maximum);
                return BSplineCurve.FromControlNet(3, control[(3 * first)..(3 * last + 4)], rangeKnots);
            }

            bool TryAbsorb(int sliver, int neighbor, ParameterInterval neighborRange, ParameterInterval expanded,
                ReadOnlySpan<Point3d> control)
            {
                var shortPiece = pieces[sliver];
                var nextPiece = pieces[neighbor];
                Span<Point3d> shortPolygon = stackalloc Point3d[4];
                ReadRawPolygon(shortPiece, shortPolygon);
                if (bounds.Contains(new Point2d(shortPolygon[1].X, shortPolygon[1].Y)) &&
                    bounds.Contains(new Point2d(shortPolygon[2].X, shortPolygon[2].Y)))
                    return false;
                if (TouchesSpecialBoundary(shortPiece) || TouchesSpecialBoundary(nextPiece))
                    return false;
                Span<Point3d> nextPolygon = stackalloc Point3d[4];
                ReadRawPolygon(nextPiece, nextPolygon);
                if (!nextPolygon.SequenceEqual(control.Slice(3 * neighbor, 4)))
                    return false;

                if (AsSplineForProjection(expanded) is not { } spatial)
                    return false;
                var (u, v) = surface.EstimateDerivativeLengths();
                return SurfaceDropClampedSpan.IsSliver(shortPolygon, bounds, new(tolerance / (u + 1), tolerance / (v + 1)),
                        spatial, new(shortPiece.Start.Parameter, shortPiece.End.Parameter), tolerance, atPole: false) &&
                    SurfaceDropClampedSpan.TryStretch(nextPolygon, neighborRange, expanded, spatial, surface, bounds, tolerance,
                        cancellationToken) is not null;
            }

            bool TouchesSpecialBoundary(Cubic piece) => boundary.Poles.ContainsKey(piece.Start.Parameter) ||
                boundary.Poles.ContainsKey(piece.End.Parameter) || IsOnClosedSeam(piece.Start.Uv) || IsOnClosedSeam(piece.End.Uv);

            static void ReadRawPolygon(Cubic piece, Span<Point3d> polygon)
            {
                var first = piece.Start;
                var last = piece.End;
                var third = (last.Parameter - first.Parameter) / 3;
                polygon[0] = ToPoint(first.Uv);
                polygon[1] = new(first.Uv.X + third * first.Rate.X, first.Uv.Y + third * first.Rate.Y, 0);
                polygon[2] = new(last.Uv.X - third * last.Rate.X, last.Uv.Y - third * last.Rate.Y, 0);
                polygon[3] = ToPoint(last.Uv);
            }

            bool CanMoveBoundaryControls(ReadOnlySpan<Point3d> control)
            {
                for (var i = 3; i < control.Length - 1; i += 3)
                {
                    var joint = control[i];
                    if (joint.X < bounds.Min.X + tolerance || joint.X > bounds.Max.X - tolerance ||
                        joint.Y < bounds.Min.Y + tolerance || joint.Y > bounds.Max.Y - tolerance)
                        return true;
                }
                return false;
            }
        }

        private BoundaryPartition ReadBoundaryCrossings(ParameterInterval range, List<double> sourceCuts)
        {
            var crossings = new Dictionary<double, List<Point2d>>();
            var poles = new Dictionary<double, List<PoleContact>>();
            PoleBoundary? constant = null;
            PoleScale? poleScale = null;
            BSplineSurface? patch = null;

            var canEnclose = CurveOnSurface.CanEncloseSpatialCrossings(curve);
            var spatialSpline = canEnclose ? AsSplineForProjection(range) : null;
            var isolated = canEnclose;
            foreach (var side in new[]
            {
                SurfaceBoundarySides.MinimumU, SurfaceBoundarySides.MinimumV,
                SurfaceBoundarySides.MaximumU, SurfaceBoundarySides.MaximumV,
            })
            {
                if (surface.TryClassifyPoleSide(bounds, side, ScaledNumber.From(DefaultPoleApproximationTolerance),
                    ref poleScale, out var exact, out var position) && exact)
                {
                    isolated = false;
                    patch ??= surface.Extract(bounds);
                    var pole = ReadPoleBoundary(side, position, patch);
                    foreach (var contact in FindPoleContacts(position, range))
                    {
                        AddPole(contact.Min);
                        if (contact.Length > 0)
                            AddPole(contact.Max);
                        if (contact == range)
                            constant ??= pole;
                    }
                    if (canEnclose && constant is null)
                    {
                        foreach (var (contact, representative) in FindOffsetPoleContacts(pole, range))
                        {
                            AddPole(contact.Min, representative);
                            if (contact.Length > 0)
                                AddPole(contact.Max, representative);
                            if (contact == range && IsConstantSpatialCurve(range))
                                constant ??= pole;
                        }
                    }
                    continue;

                    void AddPole(double parameter, double? representative = null)
                    {
                        var t = AddBoundaryCut(sourceCuts, parameter, range);
                        if (!poles.TryGetValue(t, out var locations))
                            poles.Add(t, locations = []);
                        var location = new PoleContact(pole, representative);
                        if (!locations.Contains(location))
                            locations.Add(location);
                    }
                }
                if (!canEnclose)
                    continue;
                if (spatialSpline is not null)
                    patch ??= surface.Extract(bounds);
                var hits = FindRegularBoundaryContacts(side, range, spatialSpline, patch, out var finished);
                isolated &= finished;
                foreach (var (sourceParameter, edgeParameter) in hits)
                {
                    var t = AddBoundaryCut(sourceCuts, sourceParameter, range);
                    if (!crossings.TryGetValue(t, out var points))
                        crossings.Add(t, points = []);
                    var point = BoundaryCoordinates(side, edgeParameter);
                    if (!points.Contains(point))
                        points.Add(point);
                }
            }
            return new(crossings, poles, constant, isolated);
        }

        private static double AddBoundaryCut(List<double> cuts, double t, ParameterInterval range)
        {
            var index = cuts.BinarySearch(t);
            if (index >= 0)
                return t;
            index = ~index;
            // Adjacent boundary curves can report the same contact.
            var roundoff = 128 * DropRoundoff * Math.Max(Math.Abs(t), range.Length);
            if (index > 0 && t - cuts[index - 1] <= roundoff)
                return cuts[index - 1];
            if (index < cuts.Count && cuts[index] - t <= roundoff)
                return cuts[index];
            cuts.Insert(index, t);
            return t;
        }

        private static SplineKnotSide InDomainSide(double parameter, ParameterInterval interval) =>
            parameter == interval.Max ? SplineKnotSide.Left : SplineKnotSide.Right;

        private Sample SnapToBoundaryCrossing(Sample sample, SplineKnotSide side, List<Point2d> candidates, Point2d nearby)
        {
            var best = double.PositiveInfinity;
            var selected = sample;
            var source = curve.EvaluateJet(sample.Parameter, side);
            foreach (var uv in candidates)
            {
                var gap = ParameterGap(uv, sample.Uv);
                if (gap > 1e-6 && !(IsOnClosedSeam(uv) && IsOnClosedSeam(sample.Uv) &&
                    SurfaceSeparation(uv, sample.Uv) <= tolerance / 16))
                    continue;
                var chartDistance = ParameterGap(uv, nearby);
                if (chartDistance >= best)
                    continue;
                var witness = ReadProjection(sample.Parameter, source, uv);
                if (witness.Accepted)
                {
                    selected = witness;
                    best = chartDistance;
                }
            }
            return selected;

            double ParameterGap(Point2d first, Point2d second) => Math.Max(
                Math.Abs(first.X - second.X) / bounds.Width, Math.Abs(first.Y - second.Y) / bounds.Height);
        }

        private bool HasTransverseSpatialContact(double parameter, List<Point2d> crossings)
        {
            var source = curve.EvaluateJet(parameter, SplineKnotSide.Right);
            foreach (var uv in crossings)
            {
                var contact = ReadProjection(parameter, source, uv);
                if (!contact.Accepted || contact.Distance > tolerance)
                    continue;
                if (MovesAcrossBoundary(contact, 1) || LeavesRectangle(contact))
                    return true;
            }
            return false;
        }

        private Sample? FindEnteringBoundaryBranch(Sample incoming, List<Point2d> crossings)
        {
            var source = curve.EvaluateJet(incoming.Parameter, SplineKnotSide.Right);
            Sample? best = null;
            foreach (var uv in crossings)
            {
                var contact = ReadProjection(incoming.Parameter, source, uv);
                if (contact.Accepted && contact.Distance <= tolerance && EntersRectangle(contact) &&
                    (best is null || contact.Distance < best.Value.Distance) && SurfaceSeparation(incoming.Uv, uv) <= tolerance)
                    best = contact;
            }
            return best;
        }

        private bool EntersRectangle(Sample sample) => MovesAcrossBoundary(sample, 1) && !LeavesRectangle(sample);
        private bool LeavesRectangle(Sample sample) => MovesAcrossBoundary(sample, -1);

        private bool TryContinueBetweenCrossings(Sample start, List<Point2d> entering, double endParameter,
            List<Point2d> leaving, double midpointParameter, out Sample midpoint)
        {
            midpoint = default;
            var entry = SnapToBoundaryCrossing(start, SplineKnotSide.Right, entering, start.Uv);
            if (!entry.Accepted || !EntersRectangle(entry) || !entering.Contains(entry.Uv))
                return false;

            // Both ends must reach the same interior normal projection before using
            // boundary continuation in place of an unresolved midpoint point search.
            var fromEntry = Project(midpointParameter, SplineKnotSide.Right, entry.Uv, requireLocal: true);
            if (!fromEntry.Accepted || IsOnRectangleBoundary(fromEntry.Uv))
                return false;
            var endSource = curve.EvaluateJet(endParameter, SplineKnotSide.Left);
            foreach (var uv in leaving)
            {
                var exit = ReadProjection(endParameter, endSource, uv);
                if (!exit.Accepted || !LeavesRectangle(exit) || MovesAcrossBoundary(exit, 1))
                    continue;
                var fromExit = Project(midpointParameter, SplineKnotSide.Right, uv, requireLocal: true);
                if (fromExit.Accepted && !IsOnRectangleBoundary(fromExit.Uv) && SameParameters(fromEntry.Uv, fromExit.Uv))
                {
                    midpoint = fromEntry;
                    return true;
                }
            }
            return false;
        }

        private bool MovesAcrossBoundary(Sample sample, int direction)
        {
            var du = direction * sample.Rate.X / bounds.Width;
            var dv = direction * sample.Rate.Y / bounds.Height;
            var roundoff = 128 * DropRoundoff * Math.Max(Math.Abs(du), Math.Abs(dv));
            return sample.Uv.X == bounds.Min.X && du > roundoff ||
                sample.Uv.X == bounds.Max.X && du < -roundoff ||
                sample.Uv.Y == bounds.Min.Y && dv > roundoff ||
                sample.Uv.Y == bounds.Max.Y && dv < -roundoff;
        }

        private bool IsOnClosedSeam(Point2d uv) =>
            (NearEdge(uv.X, bounds.U) && IsClosed(alongU: true)) ||
            (NearEdge(uv.Y, bounds.V) && IsClosed(alongU: false));

        private static bool NearEdge(double parameter, ParameterInterval axis) =>
            Math.Min(parameter - axis.Min, axis.Max - parameter) <= axis.Length * 1e-9;

        private bool IsClosed(bool alongU) => alongU
            ? _closedU ??= surface.IsClosed(SurfaceParameterAxis.U, bounds)
            : _closedV ??= surface.IsClosed(SurfaceParameterAxis.V, bounds);

        private Sample SelectStartingSeamSide(Sample start, double end)
        {
            // The two endpoint representatives coincide. A point inside the span tells
            // the local solve which representative belongs to the outgoing branch.
            var inside = Project(double.Lerp(start.Parameter, end, .001), SplineKnotSide.Right, null);
            if (!inside.Accepted)
                return start;
            var uv = new Point2d(OnOutgoingSide(start.Uv.X, inside.Uv.X, bounds.U, alongU: true),
                OnOutgoingSide(start.Uv.Y, inside.Uv.Y, bounds.V, alongU: false));
            var projected = ReadProjection(start.Parameter, curve.EvaluateJet(start.Parameter, SplineKnotSide.Right), uv);
            return projected.Accepted ? projected : start;

            double OnOutgoingSide(double parameter, double outgoing, ParameterInterval axis, bool alongU) =>
                NearEdge(parameter, axis) && IsClosed(alongU)
                    ? outgoing <= axis.Midpoint ? axis.Min : axis.Max
                    : parameter;
        }

        private SurfaceCurveDrop? TryGetOppositeSeamTrace(BSplineCurve uv, List<Cubic> pieces, bool alongU)
        {
            var axis = alongU ? bounds.U : bounds.V;
            var coordinate = alongU ? uv.ControlPoints[0].X : uv.ControlPoints[0].Y;
            if (coordinate != axis.Min && coordinate != axis.Max)
                return null;
            var other = alongU ? uv.ControlPoints[0].Y : uv.ControlPoints[0].X;
            var variesAlongSeam = false;
            foreach (var control in uv.ControlPoints)
            {
                if ((alongU ? control.X : control.Y) != coordinate)
                    return null;
                variesAlongSeam |= (alongU ? control.Y : control.X) != other;
            }
            if (!variesAlongSeam || !IsClosed(alongU))
                return null;

            var opposite = coordinate == axis.Min ? axis.Max : axis.Min;
            var points = uv.ControlPoints.ToArray();
            for (var i = 0; i < points.Length; i++)
                points[i] = alongU ? new(opposite, points[i].Y, 0) : new(points[i].X, opposite, 0);
            var trace = new CurveOnSurface(surface, BSplineCurve.FromControlNet(uv.Degree, points, uv.Knots), bounds);
            var distance = 0d;
            var deviation = 0d;
            foreach (var piece in pieces)
            for (var i = 0; i <= 4; i++)
            {
                var t = double.Lerp(piece.Start.Parameter, piece.End.Parameter, i / 4d);
                var side = i == 4 ? SplineKnotSide.Left : SplineKnotSide.Right;
                var candidate = trace.EvaluateUv(t, side);
                var original = uv.Evaluate(t, side);
                if (SurfaceSeparation(candidate, new(original.X, original.Y)) > tolerance / 4)
                    return null;
                var target = curve.Evaluate(t, side);
                var residual = ReadDeviation(target, candidate);
                if (!(residual <= tolerance / 4))
                    return null;
                distance = Math.Max(distance, target.OffsetFrom(trace.Evaluate(t, side)).Length);
                deviation = Math.Max(deviation, residual);
            }
            return new(trace, distance, deviation);
        }

        private BSplineCurve? TryBuildIsoparametricLine(List<Cubic> pieces, out double deviation)
        {
            deviation = 0;
            var first = pieces[0].Start;
            var last = pieces[^1].End;
            var uRoundoff = bounds.Width * 1e-9;
            var vRoundoff = bounds.Height * 1e-9;
            var sameU = Math.Abs(first.Uv.X - last.Uv.X) <= uRoundoff;
            var sameV = Math.Abs(first.Uv.Y - last.Uv.Y) <= vRoundoff;
            if (sameU == sameV)
                return null;

            var axis = sameU ? bounds.U : bounds.V;
            var constant = sameU ? first.Uv.X : first.Uv.Y;
            var final = sameU ? last.Uv.X : last.Uv.Y;
            var roundoff = sameU ? uRoundoff : vRoundoff;
            if (Math.Max(constant, final) - axis.Min <= roundoff)
                constant = axis.Min;
            else if (axis.Max - Math.Min(constant, final) <= roundoff)
                constant = axis.Max;
            var a = sameU ? new Point3d(constant, first.Uv.Y, 0) : new Point3d(first.Uv.X, constant, 0);
            var b = sameU ? new Point3d(constant, last.Uv.Y, 0) : new Point3d(last.Uv.X, constant, 0);
            var span = last.Parameter - first.Parameter;
            foreach (var piece in pieces)
            {
                for (var i = 0; i <= 4; i++)
                {
                    var fraction = i / 4d;
                    var t = double.Lerp(piece.Start.Parameter, piece.End.Parameter, fraction);
                    var point = Blend(a, b, (t - first.Parameter) / span);
                    var uv = Clamp(new(point.X, point.Y));
                    var cubic = EvaluateCubicUv(ToPoint(piece.Start.Uv), piece.First, piece.Second, ToPoint(piece.End.Uv), fraction);
                    if (SurfaceSeparation(uv, cubic) > tolerance / 4)
                        return null;
                    var side = i == 4 ? SplineKnotSide.Left : SplineKnotSide.Right;
                    var residual = ReadDeviation(curve.Evaluate(t, side), uv);
                    if (!(residual <= tolerance / 4))
                        return null;
                    deviation = Math.Max(deviation, residual);
                }
            }
            return BSplineCurve.FromControlNet(1, [a, b], [first.Parameter, first.Parameter, last.Parameter, last.Parameter]);
        }

        private Sample Project(double parameter, SplineKnotSide side, Point2d? seed, bool requireLocal = false)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var source = curve.EvaluateJet(parameter, side);
            var projected = ProjectRegular(parameter, source, seed, requireLocal);
            return _boundaryCorrespondences.Count == 0 ? projected : ProjectOnCoincidentBoundary(parameter, side, source, projected);
        }

        private Sample ProjectRegular(double parameter, CurveDerivatives3d source, Point2d? seed, bool requireLocal)
        {
            if (TryProjectRuledPole(source.Position, seed, requireLocal, out var ruled))
                return ReadProjection(parameter, source, ruled);
            var curvedPole = _higherOrderPoles.Find(pole => pole.ControlHull is not null);
            var hasCurvedPole = curvedPole.ControlHull is not null;
            if (seed is { } hint && surface.TryDropPointFromSeed(source.Position, bounds, hint, out var local,
                    normalizeTangents: hasCurvedPole))
            {
                var projection = ReadProjection(parameter, source, local.Parameters);
                if (projection.Accepted || !hasCurvedPole &&
                    (requireLocal || IsOnRectangleBoundary(local.Parameters) && projection.Distance > tolerance))
                    return projection;
            }
            if (hasCurvedPole && (seed is not null || !requireLocal) &&
                TrySeedCurvedPole(curvedPole, source.Position, seed, out var curved))
            {
                if (IsOnRectangleBoundary(curved) && SupportsPole(curvedPole, source.Position))
                    return ReadProjection(parameter, source, curved);
                if (surface.TryDropPointFromSeed(source.Position, bounds, curved, out var refined, normalizeTangents: true))
                {
                    var projection = ReadProjection(parameter, source, refined.Parameters);
                    if (projection.Accepted || IsOnRectangleBoundary(refined.Parameters) && projection.Distance > tolerance)
                        return projection;
                }
            }
            return !requireLocal && surface.TryDropPoint(source.Position, out var drop, bounds, preferredParameters: seed)
                ? ReadProjection(parameter, source, drop.Parameters)
                : new(parameter, seed ?? bounds.Midpoint, default, 0, 0, false);
        }

        private bool IsOnRectangleBoundary(Point2d uv) =>
            uv.X == bounds.Min.X || uv.X == bounds.Max.X || uv.Y == bounds.Min.Y || uv.Y == bounds.Max.Y;

        private Sample ReadProjection(double parameter, CurveDerivatives3d source, Point2d uv, Point2d? approach = null)
        {
            Span<Vector3d> partials = stackalloc Vector3d[5];
            var sideU = approach is { } fromU && fromU.X < uv.X ? SplineKnotSide.Left : InDomainSide(uv.X, bounds.U);
            var sideV = approach is { } fromV && fromV.Y < uv.Y ? SplineKnotSide.Left : InDomainSide(uv.Y, bounds.V);
            var point = surface.EvaluateDerivatives(uv.X, uv.Y, 2, partials,
                sideU, sideV);
            var offset = source.Position.OffsetFrom(point);
            var distance = offset.Length;
            if (!double.IsFinite(distance))
                throw new ArithmeticException("The surface curve drop distance exceeds double precision.");
            var magnitude = Math.Max(source.Position.MaximumMagnitude, point.MaximumMagnitude);
            var roundoff = 512 * DropRoundoff * Math.Max(1, Math.Max(magnitude, distance));
            var du = partials[2];
            var dv = partials[0];
            var duScale = du.Length;
            var dvScale = dv.Length;
            du = du.Divide(duScale);
            dv = dv.Divide(dvScale);
            if (!du.Cross(dv).TryNormalizeDirection(out var normal))
                return new(parameter, uv, default, distance, double.PositiveInfinity, false);
            var residual = offset.Cross(normal).Length;
            // Clipping locates the actual exit at a boundary. A whole-interval fit can
            // retain a constrained point whose normal-line residual fits the drop tolerance.
            var limit = !IsOnRectangleBoundary(uv) ? Math.Max(roundoff, tolerance / 16) :
                trim ? roundoff : Math.Max(roundoff, tolerance);
            if (!(residual <= limit))
                return new(parameter, uv, default, distance, residual, false);

            // Differentiate (C - S) · Su = (C - S) · Sv = 0 along the source.
            var uu = du.Dot(du) - offset.Dot(partials[4].Divide(duScale).Divide(duScale));
            var uvHessian = du.Dot(dv) - offset.Dot(partials[3].Divide(duScale).Divide(dvScale));
            var vv = dv.Dot(dv) - offset.Dot(partials[1].Divide(dvScale).Divide(dvScale));
            var determinant = uu * vv - uvHessian * uvHessian;
            var rhsU = source.FirstDerivative.Dot(du);
            var rhsV = source.FirstDerivative.Dot(dv);
            var rateU = ((vv * rhsU - uvHessian * rhsV) / determinant) / duScale;
            var rateV = ((uu * rhsV - uvHessian * rhsU) / determinant) / dvScale;
            var rate = double.IsFinite(rateU) && double.IsFinite(rateV) ? new Vector2d(rateU, rateV) : default;
            return new(parameter, uv, rate, distance, residual, true);
        }

        private Sample FindBoundary(Sample inside, Sample outside, bool requireLocal)
        {
            for (var i = 0; i < 48; i++)
            {
                var parameter = double.Lerp(inside.Parameter, outside.Parameter, .5);
                if (parameter == inside.Parameter || parameter == outside.Parameter)
                    break;
                var middle = Project(parameter, SplineKnotSide.Right, inside.Uv, requireLocal);
                if (middle.Accepted)
                    inside = middle;
                else
                    outside = middle;
            }
            return inside;
        }

        private double ReadDeviation(Point3d source, Point2d uv)
        {
            var offset = source.OffsetFrom(surface.Evaluate(uv.X, uv.Y));
            return TryEvaluateHigherOrderPoleNormal(uv, out var normal) ||
                surface.TryEvaluateNormal(uv.X, uv.Y, out normal, InDomainSide(uv.X, bounds.U), InDomainSide(uv.Y, bounds.V))
                ? offset.Cross(normal).Length : double.PositiveInfinity;
        }

        private double SurfaceSeparation(Point2d first, Point2d second) =>
            surface.Evaluate(first.X, first.Y).OffsetFrom(surface.Evaluate(second.X, second.Y)).Length;

        private Point2d EvaluateCubicUv(Point3d a, Point3d b, Point3d c, Point3d d, double fraction, bool clamp = true)
        {
            var ab = Blend(a, b, fraction);
            var bc = Blend(b, c, fraction);
            var cd = Blend(c, d, fraction);
            var uv = Blend(Blend(ab, bc, fraction), Blend(bc, cd, fraction), fraction);
            return clamp ? Clamp(new(uv.X, uv.Y)) : new(uv.X, uv.Y);
        }

        private Point2d Clamp(Point2d uv) => new(bounds.U.Clamp(uv.X), bounds.V.Clamp(uv.Y));
        private static Point3d ToPoint(Point2d uv) => new(uv.X, uv.Y, 0);
        private static Point3d Blend(Point3d first, Point3d second, double fraction) =>
            new(double.Lerp(first.X, second.X, fraction), double.Lerp(first.Y, second.Y, fraction), 0);
    }
}
