// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the bounded natural-edge pass in intersect/surface_intersector/p3.rs.

namespace TedToolkit.Geometry;

/// <summary>Contains the witnesses found by intersecting the working edges of two spline surfaces.</summary>
public sealed class SplineBoundaryIntersection
{
    private readonly SurfaceIntersectionSample[] _starts;
    private readonly SurfaceIntersectionSample[] _touches;
    private readonly SplineSurfaceIntersectionCurve[] _curves;

    internal SplineBoundaryIntersection(SurfaceIntersectionSample[] starts, SurfaceIntersectionSample[] touches,
        SplineSurfaceIntersectionCurve[] curves, SplineBoundaryTouch[]? touchCandidates = null)
    {
        (_starts, _touches, _curves) = (starts, touches, curves);
        TouchCandidates = touchCandidates ?? [];
    }

    internal ReadOnlyMemory<SplineBoundaryTouch> TouchCandidates { get; }

    /// <summary>Gets paired candidate starts for tracing inside both windows.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> StartPoints => _starts;

    /// <summary>Gets isolated boundary contacts with parameters on both supports.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> TouchingPoints => _touches;

    /// <summary>Gets positive-length boundary sections with a certified lift on each support.</summary>
    public ReadOnlySpan<SplineSurfaceIntersectionCurve> Curves => _curves;
}

internal readonly record struct SplineBoundaryTouch(SurfaceIntersectionSample Sample, BSplineCurve Boundary);

public static partial class SurfaceIntersections
{
    /// <summary>Finds curve starts, isolated contacts, and continuous sections along the working edges of a spline pair.</summary>
    /// <param name="first">The first spline support.</param>
    /// <param name="firstDomain">Its bounded positive-area working rectangle.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="secondDomain">Its bounded positive-area working rectangle.</param>
    /// <param name="tolerance">The finite positive model-space bound for the contacts and their lifts.</param>
    /// <param name="includeFirstBoundary">Whether to intersect the first rectangle's edges with the second support.</param>
    /// <param name="includeSecondBoundary">Whether to intersect the second rectangle's edges with the first support.</param>
    /// <param name="cancellationToken">Cancels searching and certifying the boundary hits.</param>
    /// <returns>The paired witnesses and sections. Starts on both boundaries follow starts on just one boundary.</returns>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">An edge intersection or its lift cannot be resolved at the supplied precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineBoundaryIntersection FindSplineBoundaryIntersections(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, double tolerance = 1e-6, bool includeFirstBoundary = true,
        bool includeSecondBoundary = true, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        ValidateSplineSectionDomain(first, firstDomain, nameof(firstDomain));
        ValidateSplineSectionDomain(second, secondDomain, nameof(secondDomain));
        cancellationToken.ThrowIfCancellationRequested();
        return new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, cancellationToken)
            .FindBoundaryIntersections(includeFirstBoundary, includeSecondBoundary);
    }

    private readonly record struct SplineWorkingEdge(bool FixedU, double Value, BSplineCurve Curve)
    {
        internal Point2d At(double t) => FixedU ? new(Value, t) : new(t, Value);

        internal SectionUvPair WithOther(double t, Point2d other, bool onFirst) =>
            onFirst ? new(At(t), other) : new(other, At(t));
    }

    private static IEnumerable<SplineWorkingEdge> ReadWorkingEdges(BSplineSurface surface, Bounds2d domain)
    {
        for (var i = 0; i < 4; i++)
            yield return ReadWorkingEdge(surface, domain, i);
    }

    private static SplineWorkingEdge ReadWorkingEdge(BSplineSurface surface, Bounds2d domain, int index)
    {
        var fixedU = index % 2 == 0;
        var fixedRange = fixedU ? domain.U : domain.V;
        var minimum = index < 2;
        var at = minimum ? fixedRange.Min : fixedRange.Max;
        var span = fixedU ? domain.V : domain.U;
        var side = minimum ? SplineKnotSide.Right : SplineKnotSide.Left;
        return new(fixedU, at, surface.ExtractIsocurve(at, nameof(at), span, fixedU, side));
    }

    private sealed partial class SplineContactSearch
    {
        public SplineBoundaryIntersection FindBoundaryIntersections(bool readFirst, bool readSecond)
        {
            var points = new List<(SectionUvPair Site, List<BSplineCurve> Edges)>();
            var starts = new List<SplineBoundaryStart>();
            var touching = new List<SurfaceIntersectionSample>();
            var touchCandidates = new List<SplineBoundaryTouch>();
            var curves = new List<SplineSurfaceIntersectionCurve>();
            if (readFirst)
                Read(first, firstDomain, second, secondDomain, onFirst: true);
            if (readSecond)
                Read(second, secondDomain, first, firstDomain, onFirst: false);

            foreach (var (site, edges) in points)
            {
                Cancellation.ThrowIfCancellationRequested();
                if (!TryRead(site, out var station) || !station.First.IsRegular || !station.Second.IsRegular ||
                    station.Gap.Length > Tolerance || curves.Any(curve => BoundarySectionCovers(curve, station)))
                    continue;
                var witness = station.ToContact().Sample;
                if (IsIsolatedBoundaryContact(station, out var kind))
                {
                    touching.Add(witness);
                    foreach (var edge in edges)
                        touchCandidates.Add(new(witness, edge));
                }
                else
                    starts.Add(new(witness, kind, station.Gap.Length));
            }
            var selected = ClusterSplineBoundaryStarts(first, firstDomain, second, secondDomain, starts.ToArray(), Tolerance, Cancellation);
            var ordered = selected.OrderBy(start =>
                OnWorkingBoundary(firstDomain, start.Sample.FirstParameters) && OnWorkingBoundary(secondDomain, start.Sample.SecondParameters))
                .Select(start => start.Sample).ToArray();
            return new(ordered, touching.ToArray(), curves.ToArray(), touchCandidates.ToArray());

            void Read(BSplineSurface owner, Bounds2d window, BSplineSurface target, Bounds2d targetWindow, bool onFirst)
            {
                var targetBounds = target.Extract(targetWindow).GetControlNetBounds();
                foreach (var edge in ReadWorkingEdges(owner, window))
                {
                    Cancellation.ThrowIfCancellationRequested();
                    var bounds = new Bounds3d(edge.Curve.ControlPoints[0]);
                    foreach (var control in edge.Curve.ControlPoints[1..])
                        bounds = bounds.Include(control);
                    if (bounds.MaximumLength == 0 || !bounds.Expand(Tolerance).TryIntersect(targetBounds, out _))
                        continue;
                    var hits = target.FindCurveContacts(edge.Curve, Tolerance, null, targetWindow, includePoints: true, Cancellation);
                    foreach (var hit in hits.Points)
                        AddPoint(edge.WithOther(hit.CurveParameter, hit.SurfaceParameters, onFirst), edge.Curve);
                    foreach (var overlap in hits.Overlaps)
                    {
                        var range = overlap.CurveParameters;
                        if (range.Length <= (edge.Curve.DomainEnd - edge.Curve.DomainStart) / 100)
                        {
                            AddPoint(ShortBoundaryStart(edge, overlap, targetWindow, onFirst), edge.Curve);
                            continue;
                        }
                        var spatial = edge.Curve.Extract(range);
                        var a = edge.At(range.Min);
                        var b = edge.At(range.Max);
                        var iso = new BSplineCurve(1, [new(a.X, a.Y, 0), new(b.X, b.Y, 0)], [range.Min, range.Min, range.Max, range.Max]);
                        var targetTrim = overlap.Trace.ParameterCurve;
                        var (uv, st) = onFirst ? (iso, targetTrim) : (targetTrim, iso);
                        if (curves.Any(section => SameBoundaryRun(section, uv, st)))
                            continue;
                        if (!BoundContactLift(spatial, uv, first, firstDomain, out var gapA, out _) ||
                            !BoundContactLift(spatial, st, second, secondDomain, out var gapB, out _))
                            throw new ArithmeticException("The spline boundary section cannot be lifted within tolerance.");
                        var p = uv.Evaluate(range.Midpoint);
                        var q = st.Evaluate(range.Midpoint);
                        var tangent = TryRead(new(new(p.X, p.Y), new(q.X, q.Y)), out var station) &&
                            station.First.Normal.Cross(station.Second.Normal).Length <= TangentNormalLimit;
                        curves.Add(new(spatial, uv, st, gapA, gapB, tangent ? SplineSectionKind.Tangent : SplineSectionKind.Crossing));
                    }
                }
            }

            void AddPoint(SectionUvPair site, BSplineCurve edge)
            {
                site = Clamp(site);
                var index = points.FindIndex(prior => SameBoundarySite(prior.Site, site));
                if (index < 0)
                    points.Add((site, [edge]));
                else if (!points[index].Edges.Contains(edge))
                    points[index].Edges.Add(edge);
            }
        }

        private SectionUvPair ShortBoundaryStart(SplineWorkingEdge edge, CurveSurfaceOverlap overlap, Bounds2d target, bool onFirst)
        {
            var span = overlap.CurveParameters;
            var other = target.Clamp(overlap.Trace.EvaluateUv(span.Min));
            var start = Clamp(edge.WithOther(span.Min, other, onFirst));
            if (!TryRead(start, out var station))
                return start;
            if (!OnWorkingBoundary(target, other))
            {
                var end = Clamp(edge.WithOther(span.Max, overlap.Trace.EvaluateUv(span.Max, SplineKnotSide.Left), onFirst));
                if (TryRead(end, out var alternative) && alternative.Gap.Length < station.Gap.Length)
                    station = alternative;
            }
            var axis = (onFirst ? 0 : 2) + (edge.FixedU ? 0 : 1);
            var hold = new HeldCoordinate(axis, edge.Value);
            var along = axis ^ 1;
            var slack = 1e-8 * (edge.Curve.DomainEnd - edge.Curve.DomainStart);
            var mode = SplineContactTraceMode.Crossing;
            if (station.Gap.Length > 0 && TryCorrect(station.Site, new(mode, GetNormalSign(station), Hold: hold), out var refined) &&
                span.Contains(Coordinate(refined.Site, along), slack) && refined.Gap.Length < station.Gap.Length)
                return refined.Site;
            return station.Site;
        }

        private bool IsIsolatedBoundaryContact(ContactStation site) => IsIsolatedBoundaryContact(site, out _);

        private bool IsIsolatedBoundaryContact(ContactStation site, out SplineBoundaryStartKind kind)
        {
            kind = SplineBoundaryStartKind.Crossing;
            var cross = site.First.Normal.Cross(site.Second.Normal);
            if (cross.Length <= TangentNormalLimit)
            {
                var sign = GetNormalSign(site);
                var tangent = Probe(site, SplineContactTraceMode.Tangent, sign);
                if (tangent.IsLocallyCoincident)
                {
                    kind = SplineBoundaryStartKind.Coincidence;
                    return false;
                }
                if (!tangent.Directions.IsEmpty)
                {
                    kind = SplineBoundaryStartKind.TangentCurve;
                    return false;
                }
                var crossing = Probe(site, SplineContactTraceMode.Crossing, sign);
                return !crossing.IsLocallyCoincident && crossing.Directions.IsEmpty;
            }
            if (!cross.TryNormalizeDirection(out var direction))
                return false;
            Span<double> rates = stackalloc double[4];
            if (!TryDropDirection(site, direction, rates))
                return false;
            var forward = false;
            var backward = false;
            var stationaryStart = 0;
            var stationaryEnd = 0;
            for (var axis = 0; axis < rates.Length; axis++)
            {
                var range = Range(axis);
                var bound = Coordinate(site.Site, axis);
                var slack = AngularRoundoff * Math.Max(range.Length, range.MaximumMagnitude);
                var chart = axis & ~1;
                var rateSlack = AngularRoundoff * double.Hypot(rates[chart], rates[chart + 1]);
                var atStart = Math.Abs(bound - range.Min) <= slack;
                var atEnd = Math.Abs(bound - range.Max) <= slack;
                forward |= atStart && rates[axis] < -rateSlack || atEnd && rates[axis] > rateSlack;
                backward |= atStart && rates[axis] > rateSlack || atEnd && rates[axis] < -rateSlack;
                if (Math.Abs(rates[axis]) <= rateSlack)
                {
                    if (atStart)
                        stationaryStart |= 1 << axis;
                    if (atEnd)
                        stationaryEnd |= 1 << axis;
                }
            }
            return forward && backward || (stationaryStart | stationaryEnd) != 0 &&
                CurvesOutOfWindow(site, rates, cross.LengthSquared, stationaryStart, stationaryEnd);
        }

        private bool CurvesOutOfWindow(ContactStation site, ReadOnlySpan<double> rates, double sineSquared,
            int stationaryStart, int stationaryEnd)
        {
            // The two normal curvatures determine the model-space acceleration perpendicular to the intersection tangent.
            var a = ReadAcceleration(first, firstDomain, site.Site.First, rates[..2]);
            var b = ReadAcceleration(second, secondDomain, site.Site.Second, rates[2..]);
            var n = site.First.Normal;
            var m = site.Second.Normal;
            var left = n.Dot(a);
            var right = m.Dot(b);
            var cosine = n.Dot(m);
            var curvature = n.Scale((left - cosine * right) / sineSquared).Add(m.Scale((right - cosine * left) / sineSquared));
            Span<double> acceleration = stackalloc double[4];
            if (!TryDrop(curvature.Subtract(a), site.First, acceleration[..2]) ||
                !TryDrop(curvature.Subtract(b), site.Second, acceleration[2..]))
                return false;
            for (var i = 0; i < acceleration.Length; i++)
            {
                var chart = i & ~1;
                var slack = AngularRoundoff * double.Hypot(acceleration[chart], acceleration[chart + 1]);
                if ((stationaryStart & (1 << i)) != 0 && acceleration[i] < -slack ||
                    (stationaryEnd & (1 << i)) != 0 && acceleration[i] > slack)
                    return true;
            }
            return false;

            static Vector3d ReadAcceleration(BSplineSurface surface, Bounds2d window, Point2d point, ReadOnlySpan<double> velocity)
            {
                Span<Vector3d> derivatives = stackalloc Vector3d[5];
                surface.EvaluateDerivatives(point.X, point.Y, 2, derivatives,
                    point.X == window.U.Min ? SplineKnotSide.Right : SplineKnotSide.Left,
                    point.Y == window.V.Min ? SplineKnotSide.Right : SplineKnotSide.Left);
                var u = velocity[0];
                var v = velocity[1];
                return derivatives[4].Scale(u * u).Add(derivatives[3].Scale(2 * u * v)).Add(derivatives[1].Scale(v * v));
            }
        }

        private bool SameBoundarySite(SectionUvPair a, SectionUvPair b) =>
            a.First.DistanceTo(b.First) <= 1e-8 * firstDomain.MaximumLength &&
            a.Second.DistanceTo(b.Second) <= 1e-8 * secondDomain.MaximumLength;

        private bool BoundarySectionCovers(SplineSurfaceIntersectionCurve curve, ContactStation station)
        {
            if (!DropWithin(curve.Curve, station.Point, Tolerance, out var hit))
                return false;
            var t = hit.Parameters.Min;
            return SameBoundarySite(station.Site, new(ReadUv(curve.FirstParameters, t), ReadUv(curve.SecondParameters, t)));
        }

        private bool SameBoundaryRun(SplineSurfaceIntersectionCurve old, BSplineCurve firstTrim, BSplineCurve secondTrim)
        {
            var oldStart = new SectionUvPair(ReadUv(old.FirstParameters, old.FirstParameters.DomainStart), ReadUv(old.SecondParameters, old.SecondParameters.DomainStart));
            var oldEnd = new SectionUvPair(ReadUv(old.FirstParameters, old.FirstParameters.DomainEnd), ReadUv(old.SecondParameters, old.SecondParameters.DomainEnd));
            var start = new SectionUvPair(ReadUv(firstTrim, firstTrim.DomainStart), ReadUv(secondTrim, secondTrim.DomainStart));
            var end = new SectionUvPair(ReadUv(firstTrim, firstTrim.DomainEnd), ReadUv(secondTrim, secondTrim.DomainEnd));
            return (SameBoundarySite(oldStart, start) && SameBoundarySite(oldEnd, end) ||
                    SameBoundarySite(oldStart, end) && SameBoundarySite(oldEnd, start)) &&
                StaysOnIso(old.FirstParameters, firstDomain) && StaysOnIso(firstTrim, firstDomain) &&
                StaysOnIso(old.SecondParameters, secondDomain) && StaysOnIso(secondTrim, secondDomain);
        }

        private static bool StaysOnIso(BSplineCurve curve, Bounds2d domain)
        {
            var a = curve.ControlPoints[0];
            var b = curve.ControlPoints[^1];
            var slack = AngularRoundoff * Math.Max(1, domain.MaximumMagnitude);
            var u = new ParameterInterval(a.X, b.X);
            var v = new ParameterInterval(a.Y, b.Y);
            var constantU = true;
            var constantV = true;
            foreach (var control in curve.ControlPoints[1..])
            {
                constantU &= Math.Abs(control.X - a.X) <= slack && v.Contains(control.Y, slack);
                constantV &= Math.Abs(control.Y - a.Y) <= slack && u.Contains(control.X, slack);
            }
            return constantU || constantV;
        }

        private static bool OnWorkingBoundary(Bounds2d domain, Point2d site)
        {
            var slack = AngularRoundoff * Math.Max(domain.MaximumLength, domain.MaximumMagnitude);
            return Math.Abs(site.X - domain.U.Min) <= slack || Math.Abs(site.X - domain.U.Max) <= slack ||
                Math.Abs(site.Y - domain.V.Min) <= slack || Math.Abs(site.Y - domain.V.Max) <= slack;
        }

        private static Point2d ReadUv(BSplineCurve curve, double t)
        {
            var p = curve.Evaluate(t);
            return new(p.X, p.Y);
        }
    }
}
