// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts deferred touching point reconciliation in intersect/surface_intersector/p3.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Reconciles isolated boundary contacts with a completed spline intersection.</summary>
    /// <param name="first">The first spline support.</param>
    /// <param name="firstDomain">Its bounded positive-area working rectangle.</param>
    /// <param name="second">The second spline support.</param>
    /// <param name="secondDomain">Its bounded positive-area working rectangle.</param>
    /// <param name="boundary">The boundary query for these supports and rectangles.</param>
    /// <param name="intersection">The intersection after tracing for these supports and rectangles.</param>
    /// <param name="tolerance">The finite positive model-space bound for the contacts.</param>
    /// <param name="cancellationToken">Cancels the reconciliation and hull checks.</param>
    /// <returns>The intersection with uncovered isolated boundary contacts added.</returns>
    /// <remarks>A crossing or shallow crossing through an isolated contact is removed when its entire curve
    /// is certified to stay within tolerance of the finite working edge that produced the contact.</remarks>
    /// <exception cref="ArgumentNullException">A support or result is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or tolerance is invalid.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public static SplineSurfaceIntersection ReconcileSplineBoundaryContacts(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, SplineBoundaryIntersection boundary, SplineSurfaceIntersection intersection,
        double tolerance = 1e-6, CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ArgumentNullException.ThrowIfNull(boundary);
        ArgumentNullException.ThrowIfNull(intersection);
        ValidateSectionTolerance(tolerance);
        ValidateSplineSectionDomain(first, firstDomain, nameof(firstDomain));
        ValidateSplineSectionDomain(second, secondDomain, nameof(secondDomain));
        cancellationToken.ThrowIfCancellationRequested();
        return new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, cancellationToken)
            .ReconcileBoundaryContacts(boundary.TouchCandidates.Span, intersection);
    }

    private readonly record struct WorkingBoundaryHit(SectionUvPair Site, int Edge);

    private sealed partial class SplinePairSection
    {
        private void ReconcileNaturalBoundaryContacts()
        {
            if (_naturalBoundaryHits is not { Count: > 0 })
                return;
            var search = new SplineContactSearch(first, firstDomain, second, secondDomain, tolerance, default, _overlaps.ToArray());
            var touches = search.ReadWorkingBoundaryTouches(_naturalBoundaryHits);
            if (touches.Length == 0)
                return;
            var previous = new SplineSurfaceIntersection(_curves.ToArray(), _points.ToArray(), _overlaps.ToArray(), _junctions.ToArray(),
                _trimCharts, _overlapPolygons.ToArray());
            var result = search.ReconcileBoundaryContacts(touches, previous);
            if (ReferenceEquals(previous, result))
                return;
            _curves.Clear();
            _curves.AddRange(result.Curves);
            _points.Clear();
            _points.AddRange(result.Points);
        }
    }

    private sealed partial class SplineContactSearch
    {
        public SplineBoundaryTouch[] ReadWorkingBoundaryTouches(List<WorkingBoundaryHit> hits)
        {
            var touches = new List<SplineBoundaryTouch>();
            var edges = new BSplineCurve?[8];
            foreach (var hit in hits)
            {
                Cancellation.ThrowIfCancellationRequested();
                if (InsideCoincidence(hit.Site) || !TryRead(hit.Site, out var station) ||
                    !station.First.IsRegular || !station.Second.IsRegular || !(station.Gap.Length < Tolerance) ||
                    !IsIsolatedBoundaryContact(station))
                    continue;
                var onFirst = hit.Edge < 4;
                var edge = edges[hit.Edge] ??= ReadWorkingEdge(onFirst ? first : second, onFirst ? firstDomain : secondDomain,
                    hit.Edge % 4).Curve;
                touches.Add(new(station.ToContact().Sample, edge));
            }
            return touches.ToArray();
        }

        public SplineSurfaceIntersection ReconcileBoundaryContacts(ReadOnlySpan<SplineBoundaryTouch> touches,
            SplineSurfaceIntersection intersection)
        {
            if (touches.IsEmpty)
                return intersection;
            var curves = new List<SplineSurfaceIntersectionCurve>(intersection.Curves.ToArray());
            var witnesses = new List<ContactStation>();
            foreach (var touch in touches)
            {
                Cancellation.ThrowIfCancellationRequested();
                var site = new SectionUvPair(touch.Sample.FirstParameters, touch.Sample.SecondParameters);
                if (!firstDomain.Contains(site.First) || !secondDomain.Contains(site.Second) ||
                    !TryRead(site, out var station) || !(station.Gap.Length < Tolerance))
                    continue;
                if (!witnesses.Any(other => SameBoundarySite(other.Site, site)))
                    witnesses.Add(station);
                curves.RemoveAll(curve => curve.Kind is SplineSectionKind.Crossing or SplineSectionKind.NearTangent &&
                    BoundarySectionCovers(curve, station) &&
                    IsCertifiedAlongBoundary(curve.Curve, touch.Boundary, Tolerance, Cancellation));
            }

            var points = new List<SurfaceIntersectionSample>(intersection.Points.ToArray());
            foreach (var station in witnesses)
            {
                Cancellation.ThrowIfCancellationRequested();
                if (!curves.Any(curve => BoundarySectionCovers(curve, station)) &&
                    !points.Any(point => SameBoundarySite(station.Site, new(point.FirstParameters, point.SecondParameters))))
                    points.Add(station.ToContact().Sample);
            }

            return points.Count == intersection.Points.Length && curves.Count == intersection.Curves.Length
                ? intersection
                : new(curves.ToArray(), points.ToArray(), intersection.Overlaps.ToArray(), intersection.Junctions.ToArray(),
                    intersection.TrimCharts, intersection.OverlapPolygons.ToArray());
        }
    }

    private static bool IsCertifiedAlongBoundary(BSplineCurve curve, BSplineCurve boundary, double tolerance, CancellationToken cancellationToken)
    {
        try
        {
            var tracePieces = ReadBoundaryHulls(curve, cancellationToken);
            var boundaryPieces = ReadBoundaryHulls(boundary, cancellationToken);
            if (tracePieces is not { Count: > 0 } || boundaryPieces is not { Count: > 0 })
                return false;

            var chords = new List<BoundaryChord>();
            foreach (var piece in boundaryPieces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = Midpoint(piece[0]);
                var b = Midpoint(piece[^1]);
                if (!b.OffsetFrom(a).TryGetLengthAndDirection(out var length, out var axis) || !double.IsFinite(length))
                    continue;
                var chord = new BoundaryChord(a, b, length, axis, 0);
                var stray = FarthestControl(piece, chord, clamp: false);
                var endError = Math.Max((piece[0] - new RoundedVector3d(a)).ScaledLength().High,
                    (piece[^1] - new RoundedVector3d(b)).ScaledLength().High);
                var gap = Math.BitIncrement(stray + endError);
                if (gap < tolerance)
                    chords.Add(chord with { Deviation = gap });
            }
            foreach (var piece in tracePieces)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!chords.Any(chord => Math.BitIncrement(FarthestControl(piece, chord, clamp: true) + chord.Deviation) < tolerance))
                    return false;
            }
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static List<RoundedVector3d[]>? ReadBoundaryHulls(BSplineCurve curve, CancellationToken cancellationToken)
    {
        if (!curve.IsClamped)
            return null;
        var result = new List<RoundedVector3d[]>();
        var controls = CertifiedSplinePieceBounds.ReadControls(curve.ControlPoints, curve.Weights, out var scale);
        var start = curve.DomainStart;
        foreach (var end in curve.Knots)
        {
            if (!(start < end && end <= curve.DomainEnd))
                continue;
            cancellationToken.ThrowIfCancellationRequested();
            var range = new ParameterInterval(start, end);
            if (!CertifiedSplinePieceBounds.CanClip(curve.Knots, curve.Degree, range))
                return null;
            var clipped = CertifiedSplinePieceBounds.Clip(controls, curve.Knots, curve.Degree, 1, range);
            var projected = new RoundedVector3d[clipped.Length];
            for (var i = 0; i < clipped.Length; i++)
            {
                var point = clipped[i];
                if (!(point.Weight.Low > 0))
                    return null;
                projected[i] = new(point.X.TightDivide(point.Weight).TightMultiply(scale),
                    point.Y.TightDivide(point.Weight).TightMultiply(scale), point.Z.TightDivide(point.Weight).TightMultiply(scale));
                if (!projected[i].IsFinite)
                    return null;
            }
            result.Add(projected);
            start = end;
        }
        return result;
    }

    private static double FarthestControl(RoundedVector3d[] controls, BoundaryChord chord, bool clamp)
    {
        var far = 0d;
        var start = new RoundedVector3d(chord.Start);
        var offset = new RoundedVector3d(chord.End) - start;
        foreach (var control in controls)
        {
            var t = Midpoint(control).OffsetFrom(chord.Start).Dot(chord.Axis) / chord.Length;
            if (!double.IsFinite(t))
                return double.PositiveInfinity;
            if (clamp)
                t = Math.Clamp(t, 0, 1);
            var gap = (control - (start + offset * t)).ScaledLength().High;
            far = Math.Max(far, gap);
        }
        return far;
    }

    private static Point3d Midpoint(RoundedVector3d point) =>
        new(double.Lerp(point.X.Low, point.X.High, .5), double.Lerp(point.Y.Low, point.Y.High, .5),
            double.Lerp(point.Z.Low, point.Z.High, .5));

    private readonly record struct BoundaryChord(Point3d Start, Point3d End, double Length, Vector3d Axis, double Deviation);
}
