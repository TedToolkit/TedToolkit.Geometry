// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts tc_tangents and tc_uv_der in tangent_tracer.rs and the refinement in tangent_curves.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Fits the ordered witnesses of a local contact trace to three aligned cubic splines.</summary>
    /// <param name="first">The first spline support.</param>
    /// <param name="firstDomain">The first working rectangle.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="secondDomain">The second working rectangle.</param>
    /// <param name="trace">The ordered contact witnesses. A closed trace repeats its first UV pair at the end.</param>
    /// <param name="mode">The constraint to apply when refining new witness points.</param>
    /// <param name="section">A chord-length parameterized space spline with certified UV lifts on success.</param>
    /// <param name="tolerance">The finite positive model-space bound for each lift.</param>
    /// <param name="cancellationToken">Cancels fitting and lift certification.</param>
    /// <returns>True if the trace can be fitted and both lifts are certified.</returns>
    /// <remarks>The two UV positions of each witness define its spatial midpoint. Failed fits publish no curves.</remarks>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, mode or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static bool TryFitSplineContactTrace(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain,
        SplineContactTrace trace, SplineContactTraceMode mode, [NotNullWhen(true)] out SplineSurfaceIntersectionCurve? section,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSplineSectionDomain(first, firstDomain, nameof(firstDomain));
        ValidateSplineSectionDomain(second, secondDomain, nameof(secondDomain));
        ValidateSectionTolerance(tolerance);
        if (mode is not (SplineContactTraceMode.Tangent or SplineContactTraceMode.Crossing))
            throw new ArgumentOutOfRangeException(nameof(mode));
        cancellationToken.ThrowIfCancellationRequested();
        section = null;
        return new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, cancellationToken)
            .TryFit(trace.Samples.Span, trace.End == SplineContactTraceEnd.Closed, mode, out section);
    }

    private sealed partial class SplineContactSearch
    {
        public bool TryFit(ReadOnlySpan<SplineTangentContact> samples, bool closed, SplineContactTraceMode mode,
            [NotNullWhen(true)] out SplineSurfaceIntersectionCurve? section)
        {
            const int maximumNodes = 6000;
            section = null;
            if (samples.Length < 2 || samples.Length > maximumNodes)
                return false;
            var nodes = new List<ContactStation>(samples.Length);
            foreach (var sample in samples)
            {
                Cancellation.ThrowIfCancellationRequested();
                var site = new SectionUvPair(sample.Sample.FirstParameters, sample.Sample.SecondParameters);
                if (!site.First.IsFinite || !site.Second.IsFinite || !firstDomain.Contains(site.First) || !secondDomain.Contains(site.Second) ||
                    InsideCoincidence(site) || !TryRead(site, out var node) || node.Gap.Length > Tolerance)
                    return false;
                if (nodes.Count != 0 && nodes[^1].Site == site)
                    continue;
                nodes.Add(node);
            }
            if (nodes.Count < 2 || closed && (nodes.Count < 4 || nodes[0].Site != nodes[^1].Site))
                return false;
            var sign = GetNormalSign(nodes[0]);
            if (mode == SplineContactTraceMode.Tangent && nodes.Any(node => node.NormalGap(sign).Length > TangentNormalLimit))
                return false;

            var retryPasses = MaximumUnenclosedContactPasses;
            var retryProbes = MaximumUnenclosedContactProbes;
            try
            {
                for (var pass = 0; pass <= 12; pass++)
                {
                    Cancellation.ThrowIfCancellationRequested();
                    if (!TryBuildContactFit(nodes, closed, out var fit))
                        return false;
                    if (pass < 12)
                    {
                        var refined = RefineContactSpans(nodes, fit, mode, sign);
                        if (refined is not null)
                        {
                            if (refined.Count > maximumNodes)
                                return false;
                            nodes = refined;
                            continue;
                        }
                    }
                    if (!FitAvoidsCoincidence(fit))
                        return false;
                    var firstCertified = BoundContactLift(fit.Spatial, fit.FirstUv, first, firstDomain, out var firstGap, out var failed);
                    if (!firstCertified || !BoundContactLift(fit.Spatial, fit.SecondUv, second, secondDomain, out var secondGap, out failed))
                    {
                        if (closed || mode != SplineContactTraceMode.Crossing || pass == 12 || retryPasses-- == 0 ||
                            failed is not { } interval ||
                            RefineUnenclosedContactSpan(nodes, fit, interval, failedOnFirst: !firstCertified,
                                sign, maximumNodes, ref retryProbes) is not { } recovered)
                            return false;
                        nodes = recovered;
                        continue;
                    }
                    section = new(fit.Spatial, fit.FirstUv, fit.SecondUv, firstGap, secondGap,
                        mode == SplineContactTraceMode.Tangent ? SplineSectionKind.Tangent : SplineSectionKind.Crossing);
                    return true;
                }
            }
            catch (ArithmeticException)
            {
                return false;
            }
            return false;
        }

        private bool TryBuildContactFit(List<ContactStation> nodes, bool closed, out ContactFit fit)
        {
            fit = default;
            var count = nodes.Count;
            var stations = new double[count];
            var xyz = new Point3d[count];
            var uv = new Point3d[count];
            var st = new Point3d[count];
            for (var i = 0; i < count; i++)
            {
                var point = nodes[i];
                xyz[i] = point.Point;
                uv[i] = InPlane(point.Site.First);
                st[i] = InPlane(point.Site.Second);
                if (i > 0)
                {
                    stations[i] = stations[i - 1] + xyz[i].OffsetFrom(xyz[i - 1]).Length;
                    if (!(stations[i] > stations[i - 1] && double.IsFinite(stations[i])))
                        return false;
                }
            }
            if (stations[^1] < 10 * Tolerance)
                return false;
            var direction = BesselDerivatives(xyz, stations, closed);
            var firstRates = BesselDerivatives(uv, stations, closed);
            var secondRates = BesselDerivatives(st, stations, closed);
            Span<double> pullback = stackalloc double[4];
            for (var i = 0; i < count; i++)
            {
                Cancellation.ThrowIfCancellationRequested();
                if (!direction[i].TryNormalizeDirection(out var unit) || !firstRates[i].IsFinite || !secondRates[i].IsFinite)
                    return false;
                direction[i] = unit;
                if (TryDropDirection(nodes[i], unit, pullback) &&
                    double.Hypot(pullback[0], pullback[1]) <= 2 * firstRates[i].Length + 1e-12 &&
                    double.Hypot(pullback[2], pullback[3]) <= 2 * secondRates[i].Length + 1e-12)
                {
                    firstRates[i] = new(pullback[0], pullback[1], 0);
                    secondRates[i] = new(pullback[2], pullback[3], 0);
                }
            }
            LimitTraceAtEdges(firstDomain, stations, uv, firstRates, closed, []);
            LimitTraceAtEdges(secondDomain, stations, st, secondRates, closed, []);
            fit = new(BuildHermiteTrace(xyz, direction, stations), BuildHermiteTrace(uv, firstRates, stations),
                BuildHermiteTrace(st, secondRates, stations), stations);
            return true;
        }

        private List<ContactStation>? RefineContactSpans(List<ContactStation> nodes, ContactFit fit, SplineContactTraceMode mode, double sign)
        {
            var refined = new List<ContactStation>(nodes.Count) { nodes[0] };
            for (var i = 1; i < nodes.Count; i++)
            {
                Cancellation.ThrowIfCancellationRequested();
                var a = nodes[i - 1];
                var b = nodes[i];
                var chord = b.Point.OffsetFrom(a.Point);
                var t = double.Lerp(fit.Stations[i - 1], fit.Stations[i], .5);
                if (chord.TryGetLengthAndDirection(out var length, out var direction) && length >= 10 * Tolerance)
                {
                    var midpoint = fit.Spatial.Evaluate(t);
                    var guess = new SectionUvPair(Midpoint(a.Site.First, b.Site.First), Midpoint(a.Site.Second, b.Site.Second));
                    if (TryCorrect(guess, new(mode, sign, new ContactPlane(midpoint, direction)), out var on) && !InsideCoincidence(on.Site) &&
                        on.Site != a.Site && on.Site != b.Site && on.Point.OffsetFrom(midpoint).Length <= .25 * length)
                    {
                        var uv = fit.FirstUv.Evaluate(t);
                        var st = fit.SecondUv.Evaluate(t);
                        var error = Math.Max(on.Point.OffsetFrom(midpoint).Length,
                            Math.Max(GapToLift(on.Point, uv, first, firstDomain), GapToLift(on.Point, st, second, secondDomain)));
                        if (error > Tolerance / 2)
                            refined.Add(on);
                    }
                }
                refined.Add(b);
            }
            return refined.Count > nodes.Count ? refined : null;
        }

        private bool BoundContactLift(BSplineCurve curve, BSplineCurve trim, BSplineSurface support, Bounds2d domain,
            out double gap, out ParameterInterval? failedInterval)
        {
            gap = default;
            failedInterval = null;
            // Checking the control hull keeps the complete parameter curve in the working rectangle.
            foreach (var control in trim.ControlPoints)
                if (!domain.Contains(new(control.X, control.Y)))
                    return false;
            return CurveGapQueries.TryBoundContactLiftGap(curve, trim, support, Tolerance, Cancellation,
                out gap, out failedInterval) && gap <= Tolerance;
        }

        private static double GapToLift(Point3d point, Point3d trim, BSplineSurface support, Bounds2d domain) =>
            domain.Contains(new(trim.X, trim.Y)) ? point.OffsetFrom(support.Evaluate(trim.X, trim.Y)).Length : double.PositiveInfinity;

        private static Point3d InPlane(Point2d point) => new(point.X, point.Y, 0);

        private static Point2d Midpoint(Point2d a, Point2d b) => new(double.Lerp(a.X, b.X, .5), double.Lerp(a.Y, b.Y, .5));

        private readonly record struct ContactFit(BSplineCurve Spatial, BSplineCurve FirstUv, BSplineCurve SecondUv, double[] Stations);
    }
}
