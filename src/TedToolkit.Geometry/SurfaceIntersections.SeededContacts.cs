// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts seed discovery and directed branch assembly in intersect/surface_intersector/tangent_curves.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Traces certified tangential sections and crossing branches starting from paired surface witnesses.</summary>
    /// <param name="first">The first spline support.</param>
    /// <param name="firstDomain">The first working rectangle.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="secondDomain">The second working rectangle.</param>
    /// <param name="seeds">Candidate UV pairs inside both working rectangles. The model-space location comes from evaluating the two supports.</param>
    /// <param name="tolerance">The finite positive bound for each curve's UV lift.</param>
    /// <param name="cancellationToken">Cancels discovery, tracing or certification.</param>
    /// <returns>Certified curves and crossing junctions found from the supplied seeds.</returns>
    /// <remarks>The search explores local tangencies and branches incident to them. A closed curve repeats the same UV pair.
    /// On a shared support, tracing requires disjoint working rectangles.</remarks>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, seed, or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineSurfaceIntersection FindSplineContactSections(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, ReadOnlySpan<SurfaceIntersectionSample> seeds, double tolerance = 1e-6,
        CancellationToken cancellationToken = default) =>
        RefineSplineContactSections(first, firstDomain, second, secondDomain, [], seeds, tolerance, cancellationToken);

    /// <summary>Traces paired contact seeds and reconciles them with sections from an earlier intersection pass.</summary>
    /// <param name="first">The first spline support.</param>
    /// <param name="firstDomain">The first working rectangle.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="secondDomain">The second working rectangle.</param>
    /// <param name="existing">The earlier fitted sections on the same supports and rectangles.</param>
    /// <param name="seeds">Candidate UV pairs inside both rectangles.</param>
    /// <param name="tolerance">The finite positive model-space bound for new lifts.</param>
    /// <param name="cancellationToken">Cancels discovery, tracing or reconciliation.</param>
    /// <returns>The retained sections, certified replacements and crossing junctions found from the seeds.</returns>
    /// <remarks>Coverage is tested using model-space samples and their paired UV witnesses. Existing section objects are reused when they cover the new trace.
    /// On a shared support, tracing requires disjoint working rectangles.</remarks>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, seed or tolerance is invalid.</exception>
    /// <exception cref="ArgumentException">An existing section or its curve is null.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineSurfaceIntersection RefineSplineContactSections(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, ReadOnlySpan<SplineSurfaceIntersectionCurve> existing,
        ReadOnlySpan<SurfaceIntersectionSample> seeds, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ValidateContactRefinement(first, firstDomain, second, secondDomain, existing, seeds, tolerance, cancellationToken);
        return new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, cancellationToken).TraceSeeds(seeds, existing);
    }

    /// <summary>Refines contacts in an intersection result while preserving its common regions.</summary>
    /// <param name="first">The first spline support.</param>
    /// <param name="firstDomain">The first working rectangle.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="secondDomain">The second working rectangle.</param>
    /// <param name="existing">The intersection result for the same supports and rectangles.</param>
    /// <param name="seeds">Candidate UV pairs inside both rectangles.</param>
    /// <param name="tolerance">The finite positive model-space bound for new lifts.</param>
    /// <param name="cancellationToken">Cancels discovery, tracing or reconciliation.</param>
    /// <returns>The updated intersection result, including retained sections and common regions.</returns>
    /// <remarks>Seeds in the interiors of both cells of a common region are excluded. New sections can terminate on the region boundary.
    /// On a shared support, tracing requires disjoint working rectangles.</remarks>
    /// <exception cref="ArgumentNullException">A support or the intersection result is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain, seed or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineSurfaceIntersection RefineSplineIntersectionContacts(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, SplineSurfaceIntersection existing,
        ReadOnlySpan<SurfaceIntersectionSample> seeds, double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(existing);
        ValidateContactRefinement(first, firstDomain, second, secondDomain, existing.Curves, seeds, tolerance, cancellationToken);
        return RefineContactIntersection(first, firstDomain, second, secondDomain, existing, seeds, tolerance, cancellationToken);
    }

    private static void ValidateContactRefinement(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain,
        ReadOnlySpan<SplineSurfaceIntersectionCurve> existing, ReadOnlySpan<SurfaceIntersectionSample> seeds, double tolerance,
        CancellationToken cancellationToken)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSplineSectionDomain(first, firstDomain, nameof(firstDomain));
        ValidateSplineSectionDomain(second, secondDomain, nameof(secondDomain));
        ValidateSectionTolerance(tolerance);
        cancellationToken.ThrowIfCancellationRequested();
        foreach (var section in existing)
            if (section?.Curve is null || section.FirstParameters is null || section.SecondParameters is null)
                throw new ArgumentException("Each existing section needs a spatial curve and both parameter curves.", nameof(existing));
        foreach (var seed in seeds)
            if (!seed.FirstParameters.IsFinite || !seed.SecondParameters.IsFinite ||
                !firstDomain.Contains(seed.FirstParameters) || !secondDomain.Contains(seed.SecondParameters))
                throw new ArgumentOutOfRangeException(nameof(seeds));
    }

    private static SplineSurfaceIntersection RefineContactIntersection(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second,
        Bounds2d secondDomain, SplineSurfaceIntersection existing, ReadOnlySpan<SurfaceIntersectionSample> seeds, double tolerance,
        CancellationToken cancellationToken)
    {
        var overlaps = existing.Overlaps.ToArray();
        var search = new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, cancellationToken, overlaps);
        var result = search.TraceSeeds(seeds, existing.Curves);
        var junctions = new List<SurfaceIntersectionSample>(existing.Junctions.ToArray());
        foreach (var node in result.Junctions)
            if (junctions.All(old => old.Point.OffsetFrom(node.Point).Length > tolerance / 64))
                junctions.Add(node);
        var sections = result.Curves.ToArray();
        var oldSections = existing.Curves.ToArray();
        var added = sections.Where(section => oldSections.All(old => !ReferenceEquals(section, old))).ToArray();
        var points = existing.Points.ToArray();
        if (added.Length != 0)
            points = points.Where(point => !added.Any(section => search.CoversSameContact(section, point, tolerance))).ToArray();
        return new(sections, points, overlaps, junctions.ToArray(), existing.TrimCharts, existing.OverlapPolygons.ToArray());
    }

    internal static bool HasTrivialSplineContact(BSplineSurface first, Bounds2d firstDomain, BSplineSurface second, Bounds2d secondDomain) =>
        ReferenceEquals(first, second) && !firstDomain.IsDisjointFrom(secondDomain);

    private sealed partial class SplineContactSearch
    {
        public SplineSurfaceIntersection TraceSeeds(ReadOnlySpan<SurfaceIntersectionSample> seeds,
            ReadOnlySpan<SplineSurfaceIntersectionCurve> existing = default)
        {
            if (HasTrivialSplineContact(first, firstDomain, second, secondDomain))
                return new(existing.ToArray(), [], [], [], null);
            var traces = new List<TracedContactSection>();
            var examined = new List<ContactStation>();
            var tracedEnds = new List<SurfaceIntersectionSample>();
            var nodes = new List<ContactNode>();
            var size = Size;
            if (!(size > 0 && double.IsFinite(size)))
                return new(existing.ToArray(), [], [], [], null);
            var near = Math.Max(100 * Tolerance, 1e-4 * size);
            var cluster = Math.Cos(Math.PI / 6);
            foreach (var curve in existing)
            {
                Cancellation.ThrowIfCancellationRequested();
                if (curve.Kind == SplineSectionKind.CoincidentBoundary || IsDegenerateContactCurve(curve.Curve) ||
                    !(curve.FirstLiftDeviationBound <= Tolerance && curve.SecondLiftDeviationBound <= Tolerance))
                    continue;
                var from = ReadCurveSite(curve, curve.Curve.DomainStart);
                var to = ReadCurveSite(curve, curve.Curve.DomainEnd);
                if (SameBoundarySite(from, to))
                    continue;
                AddBoundaryEnd(curve.Curve.Evaluate(curve.Curve.DomainStart), from);
                AddBoundaryEnd(curve.Curve.Evaluate(curve.Curve.DomainEnd, SplineKnotSide.Left), to);
            }
            foreach (var sample in seeds)
            {
                Cancellation.ThrowIfCancellationRequested();
                var site = new SectionUvPair(sample.FirstParameters, sample.SecondParameters);
                if (InsideCoincidence(site) || !TryRead(site, out var seed) || seed.Gap.Length > .01 * size ||
                    Math.Abs(seed.First.Normal.Dot(seed.Second.Normal)) < Math.Cos(Math.PI / 18) ||
                    HasTangentTraceNear(seed))
                    continue;
                var sign = GetNormalSign(seed);
                if (!TryCorrect(site, new(SplineContactTraceMode.Tangent, sign), out var contact) || InsideCoincidence(contact.Site) ||
                    examined.Any(prior => prior.Point.OffsetFrom(contact.Point).Length < near && SameChartVisit(prior.Site, contact.Site)) ||
                    HasTangentTraceNear(contact))
                    continue;
                examined.Add(contact);
                var tangential = Probe(contact, SplineContactTraceMode.Tangent, sign);
                if (tangential.IsLocallyCoincident)
                    continue;
                var directions = tangential.Directions.Span;
                if (directions.Length != 0)
                {
                    var candidate = new SplineBoundaryStart(contact.ToContact().Sample, SplineBoundaryStartKind.TangentCurve, contact.Gap.Length);
                    if (IsTracedBoundaryStartConsumed(first, firstDomain, second, secondDomain, candidate, tracedEnds, Tolerance))
                        continue;
                    if (directions.Length <= 2)
                        TraceBranch(contact, directions[0], directions.Length == 2 ? directions[1] : directions[0].Scale(-1),
                            SplineContactTraceMode.Tangent, sign);
                    else
                        foreach (var direction in directions)
                            TraceBranch(contact, direction, null, SplineContactTraceMode.Tangent, sign);
                }
                else if (Meets(contact.Site))
                    AddNode(contact, sign);
            }

            for (var i = 0; i < nodes.Count && i < 50; i++)
            {
                Cancellation.ThrowIfCancellationRequested();
                foreach (var chart in nodes[i].Charts)
                    TraceNodeChart(chart);
            }
            var curves = ReconcileContactSections(existing, traces, nodes.Count > 0, near, size);
            return new(curves, [], [], nodes.Select(node => node.Station.ToContact().Sample).ToArray(), null);

            bool HasTangentTraceNear(ContactStation station) => traces.Any(trace => trace.Curve.Kind == SplineSectionKind.Tangent &&
                IsNearPairedTrace(trace, station.Point, station.Site));

            bool IsNearPairedTrace(TracedContactSection trace, Point3d point, SectionUvPair site) =>
                NearContactPath(point, trace.Samples, near) &&
                DropWithin(trace.Curve.Curve, point, Math.Max(near, .001 * size), out var hit) &&
                SameChartVisit(site, ReadCurveSite(trace.Curve, hit.Parameters.Min));

            void AddBoundaryEnd(Point3d point, SectionUvPair site)
            {
                if (firstDomain.Contains(site.First) && secondDomain.Contains(site.Second) &&
                    OnWorkingBoundary(firstDomain, site.First) && OnWorkingBoundary(secondDomain, site.Second))
                    tracedEnds.Add(new(point, site.First, site.Second));
            }

            void AddNode(ContactStation station, double sign)
            {
                if (InsideCoincidence(station.Site) || nodes.Any(node => node.Station.Point.OffsetFrom(station.Point).Length < near))
                    return;
                var charts = ReadNodeCharts(station, sign);
                var rays = charts.SelectMany(chart => chart.Directions).ToArray();
                if (rays.Length >= 2 && rays.Any(direction => Math.Abs(direction.Dot(rays[0])) <= cluster))
                    nodes.Add(new(station, charts));
            }

            void TraceNodeChart(ContactNodeChart chart)
            {
                var (station, rays) = chart;
                var sign = GetNormalSign(station);
                var visited = new bool[rays.Length];
                for (var i = 0; i < rays.Length; i++)
                {
                    var ray = rays[i];
                    var ahead = station.Point.Along(ray, .002 * size);
                    if (visited[i] || traces.Any(trace => trace.Curve.Kind == SplineSectionKind.Crossing &&
                        IsNearPairedTrace(trace, ahead, station.Site)))
                        continue;
                    Vector3d? reverse = null;
                    var best = -Math.Cos(Math.PI / 4);
                    var opposite = -1;
                    for (var j = i + 1; j < rays.Length; j++)
                    {
                        var dot = ray.Dot(rays[j]);
                        if (!visited[j] && dot < best)
                            (best, opposite) = (dot, j);
                    }
                    if (opposite >= 0)
                    {
                        reverse = rays[opposite];
                        visited[opposite] = true;
                    }
                    TraceBranch(station, ray, reverse, SplineContactTraceMode.Crossing, sign);
                }
            }

            void TraceBranch(ContactStation start, Vector3d forward, Vector3d? backward,
                SplineContactTraceMode mode, double sign)
            {
                var trace = March(start, forward, mode, sign, Known());
                CollectNodes(trace);
                var closed = trace.End == SplineContactTraceEnd.Closed;
                var samples = ReadBranch(trace);
                if (!closed && backward is { } reverse)
                {
                    var other = March(start, reverse, mode, sign, Known());
                    CollectNodes(other);
                    var tail = ReadBranch(other);
                    if (other.End == SplineContactTraceEnd.Closed)
                    {
                        samples = tail;
                        closed = true;
                    }
                    else if (tail.Length > 0)
                    {
                        Array.Reverse(tail);
                        samples = [.. tail, .. samples.Skip(1)];
                    }
                }
                if (!TryFit(samples, closed, mode, out var curve))
                    return;
                traces.Add(new(curve, samples));
                if (!closed)
                {
                    Record(samples[0].Sample);
                    Record(samples[^1].Sample);
                }

                void Record(SurfaceIntersectionSample sample) =>
                    AddBoundaryEnd(sample.Point, new(sample.FirstParameters, sample.SecondParameters));

                Point3d[] Known() => mode == SplineContactTraceMode.Crossing ? nodes.Select(node => node.Station.Point).ToArray() : [];

                void CollectNodes(SplineContactTrace branch)
                {
                    foreach (var sample in branch.Junctions.Span)
                        if (TryRead(new(sample.Sample.FirstParameters, sample.Sample.SecondParameters), out var station))
                            AddNode(station, GetNormalSign(station));
                }
            }

            static SplineTangentContact[] ReadBranch(SplineContactTrace trace) => trace.End is
                SplineContactTraceEnd.Boundary or SplineContactTraceEnd.Closed or SplineContactTraceEnd.Junction or
                SplineContactTraceEnd.CoincidentBoundary ? trace.Samples.ToArray() : [];
        }

        private readonly record struct ContactNode(ContactStation Station, ContactNodeChart[] Charts);
        private readonly record struct TracedContactSection(SplineSurfaceIntersectionCurve Curve, SplineTangentContact[] Samples);

        private static bool NearContactPath(Point3d point, ReadOnlySpan<SplineTangentContact> trace, double tolerance)
        {
            for (var i = 1; i < trace.Length; i++)
            {
                var start = trace[i - 1].Sample.Point;
                var chord = trace[i].Sample.Point.OffsetFrom(start);
                if (!chord.TryGetLengthAndDirection(out var length, out var direction))
                    continue;
                var along = Math.Clamp(point.OffsetFrom(start).Dot(direction), 0, length);
                if (point.OffsetFrom(start.Along(direction, along)).Length < Math.Max(tolerance, .02 * length))
                    return true;
            }
            return false;
        }
    }
}
