// Follows the bounded surface intersection and paired pcurve contract in
// SolidCore's surface/surface/p2.rs and intersect/surface_intersector/p5.rs.
namespace TedToolkit.Geometry;

/// <summary>Classifies a bounded section of two spline surfaces.</summary>
public enum SplineSectionKind
{
    /// <summary>The two surfaces cross along the section.</summary>
    Crossing,
    /// <summary>The supporting surfaces share a tangent plane along the section.</summary>
    Tangent,
    /// <summary>The section bounds a two-dimensional common region.</summary>
    CoincidentBoundary,
    /// <summary>The two surfaces cross at a shallow angle along the section.</summary>
    NearTangent,
}

/// <summary>A spatial curve and its two UV curves on one parameter interval.</summary>
/// <param name="Curve">The spatial spline.</param>
/// <param name="FirstParameters">The UV curve in the first input's coordinates.</param>
/// <param name="SecondParameters">The UV curve in the second input's coordinates.</param>
/// <param name="FirstLiftDeviationBound">A model-space bound for the first UV lift.</param>
/// <param name="SecondLiftDeviationBound">A model-space bound for the second UV lift.</param>
/// <param name="Kind">The geometric classification of the section.</param>
public sealed record SplineSurfaceIntersectionCurve(BSplineCurve Curve, BSplineCurve FirstParameters,
    BSplineCurve SecondParameters, double FirstLiftDeviationBound, double SecondLiftDeviationBound, SplineSectionKind Kind);

/// <summary>Represents a bounded common region in both input spline parameter domains.</summary>
/// <param name="FirstDomain">The coincident UV cell on the first spline.</param>
/// <param name="SecondDomain">The corresponding coincident UV cell on the second spline.</param>
public readonly record struct SplineSurfaceOverlap(Bounds2d FirstDomain, Bounds2d SecondDomain);

/// <summary>A convex common region of two affine spline cells, with corresponding vertices on both supports.</summary>
public sealed class SplineSurfaceOverlapPolygon
{
    private readonly SurfaceIntersectionSample[] _vertices;

    internal SplineSurfaceOverlapPolygon(SurfaceIntersectionSample[] vertices) => _vertices = vertices;

    /// <summary>Gets the vertices counterclockwise in the first chart, without a repeated closing vertex.</summary>
    /// <remarks>The boundary edges and interior correspondence are affine in both charts.</remarks>
    public ReadOnlySpan<SurfaceIntersectionSample> Vertices => _vertices;
}

internal readonly record struct CoincidentSplineTrimPair(BSplineCurve Source, BSplineCurve Target);

internal readonly record struct CoincidentSplineTrimCharts(
    Func<BSplineCurve, CancellationToken, CoincidentSplineTrimPair[]> FirstToSecond,
    Func<BSplineCurve, CancellationToken, CoincidentSplineTrimPair[]> SecondToFirst)
{
    internal static CoincidentSplineTrimCharts ForWholeCurves(Func<BSplineCurve, BSplineCurve> firstToSecond,
        Func<BSplineCurve, BSplineCurve> secondToFirst) =>
        new((curve, _) => [new(curve, firstToSecond(curve))], (curve, _) => [new(curve, secondToFirst(curve))]);
}

/// <summary>Represents the sections, contacts, and common regions of two bounded spline surfaces.</summary>
public sealed partial class SplineSurfaceIntersection
{
    internal ICurve3d? ConicSupport { get; init; }

    private readonly SplineSurfaceIntersectionCurve[] _curves;
    private readonly SurfaceIntersectionSample[] _points;
    private readonly SurfaceIntersectionSample[] _junctions;
    private readonly SplineSurfaceOverlap[] _overlaps;
    private readonly SplineSurfaceOverlapPolygon[] _overlapPolygons;

    internal SplineSurfaceIntersection(SplineSurfaceIntersectionCurve[] curves, SurfaceIntersectionSample[] points,
        SplineSurfaceOverlap[] overlaps, SurfaceIntersectionSample[] junctions, CoincidentSplineTrimCharts? trimCharts,
        SplineSurfaceOverlapPolygon[]? overlapPolygons = null)
    {
        _curves = curves;
        _points = points;
        _overlaps = overlaps;
        _overlapPolygons = overlapPolygons ?? [];
        _junctions = junctions;
        TrimCharts = trimCharts;
    }

    internal CoincidentSplineTrimCharts? TrimCharts { get; }

    /// <summary>Gets the positive-length pieces in model space and both UV domains.</summary>
    public ReadOnlySpan<SplineSurfaceIntersectionCurve> Curves => _curves;

    /// <summary>Gets isolated contacts with coordinates on both input surfaces.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;

    /// <summary>Gets tangent contacts where crossing branches meet, with one original UV witness on each surface.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Junctions => _junctions;

    /// <summary>Gets common regions with a rectangular domain in each UV chart.</summary>
    public ReadOnlySpan<SplineSurfaceOverlap> Overlaps => _overlaps;

    /// <summary>Gets common affine regions whose corresponding UV cells include a nonrectangular polygon.</summary>
    public ReadOnlySpan<SplineSurfaceOverlapPolygon> OverlapPolygons => _overlapPolygons;
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two bounded tensor-product spline surfaces.</summary>
    /// <param name="first">The first polynomial or positive-weight rational surface.</param>
    /// <param name="firstDomain">A finite positive-area rectangle inside its active domain.</param>
    /// <param name="second">The second polynomial or positive-weight rational surface.</param>
    /// <param name="secondDomain">A finite positive-area rectangle inside its active domain.</param>
    /// <param name="tolerance">The finite positive model-space bound for either lift.</param>
    /// <returns>Clipped sections, isolated contacts, tangent junctions, and common UV cells.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section or its lift cannot be resolved at the supplied precision.</exception>
    public static SplineSurfaceIntersection IntersectSplines(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, double tolerance = 1e-6) =>
        IntersectSplineSupports(first, firstDomain, second, secondDomain, tolerance, useTrimBoundaries: false);

    internal static SplineSurfaceIntersection IntersectSplineSupports(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, double tolerance, bool useTrimBoundaries, bool preferRegularRuledSections = false,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        ValidateSplineSectionDomain(first, firstDomain, nameof(firstDomain));
        ValidateSplineSectionDomain(second, secondDomain, nameof(secondDomain));
        cancellationToken.ThrowIfCancellationRequested();
        if (!useTrimBoundaries && firstDomain == secondDomain &&
            CoincidentPrismRims(first, second, firstDomain, tolerance, cancellationToken) is { } rims)
            return rims;
        if (!useTrimBoundaries && first.ControlPoints.Length != second.ControlPoints.Length &&
            firstDomain == first.ActiveSurfaceBounds && secondDomain == second.ActiveSurfaceBounds &&
            SplinePairSection.ReadExactOverlap(first, second, tolerance, cancellationToken) is { } overlap)
            return overlap;
        if (ReferenceEquals(first, second) && firstDomain.IsDisjointFrom(secondDomain))
        {
            // Keep the source parameters while comparing two separate charts of the same support.
            first = first.Extract(firstDomain);
            second = second.Extract(secondDomain);
        }
        return new SplinePairSection(first, firstDomain, second, secondDomain, tolerance, useTrimBoundaries,
            preferRegularRuledSections).Intersect(cancellationToken);
    }

    private static void ValidateSplineSectionDomain(BSplineSurface surface, Bounds2d domain, string name)
    {
        surface.ValidateActiveDomain(domain, name);
        if (!(domain.Width > 0 && double.IsFinite(domain.Width) && domain.Height > 0 && double.IsFinite(domain.Height)))
            throw new ArgumentOutOfRangeException(name);
    }

    internal static bool HaveIdenticalSplineCharts(BSplineSurface first, BSplineSurface second) =>
        ReferenceEquals(first, second) ||
        (first.DegreeU == second.DegreeU && first.DegreeV == second.DegreeV &&
         first.KnotsU.SequenceEqual(second.KnotsU) && first.KnotsV.SequenceEqual(second.KnotsV) &&
         first.Weights.SequenceEqual(second.Weights) && first.ControlPoints.SequenceEqual(second.ControlPoints));

    private sealed partial class SplinePairSection(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, double tolerance, bool useTrimBoundaries, bool preferRegularRuledSections = false)
    {
        private static readonly Bounds2d UnitSquare = new(0, 0, 1, 1);
        private static readonly PlanarSurface3d ResidualPlane = new(default, new(1, 0, 0), new(0, 1, 0));
        private readonly List<SplineSurfaceIntersectionCurve> _curves = [];
        private readonly List<SurfaceIntersectionSample> _points = [];
        private readonly List<SurfaceIntersectionSample> _junctions = [];
        private readonly List<SplineSurfaceOverlap> _overlaps = [];
        private readonly List<SplineSurfaceOverlapPolygon> _overlapPolygons = [];
        private readonly Point3d _origin = first.Evaluate(firstDomain.U.Midpoint, firstDomain.V.Midpoint);
        private CoincidentSplineTrimCharts? _trimCharts;
        private StationaryContactSearch? _contactIdentity;

        public SplineSurfaceIntersection Intersect(CancellationToken cancellationToken)
        {
            var resolved = TryIntersectMatchedProjection() || TryIntersectAffinePlane() || TryIntersectRuled() || TryIntersectRevolved();
            if (!resolved)
            {
                _naturalBoundaryHits = [];
                IntersectDistinctCharts(cancellationToken);
            }
            cancellationToken.ThrowIfCancellationRequested();
            RecoverStationaryContacts(resolved, cancellationToken);
            RecoverContactSections(reconcileExisting: !resolved, cancellationToken);
            ReconcileNaturalBoundaryContacts();
            SplitSingularSections(cancellationToken);
            ReadSectionJunctions();
            cancellationToken.ThrowIfCancellationRequested();
            return new(_curves.ToArray(), _points.ToArray(), _overlaps.ToArray(), _junctions.ToArray(), _trimCharts);
        }

        private void RecoverContactSections(bool reconcileExisting, CancellationToken cancellationToken)
        {
            if (HasTrivialSplineContact(first, firstDomain, second, secondDomain) ||
                !reconcileExisting && _curves.Exists(section => section.Kind != SplineSectionKind.CoincidentBoundary))
                return;
            var seeds = new List<SurfaceIntersectionSample>(_points);
            seeds.AddRange(_junctions);
            foreach (var section in _curves)
                if (section.Kind != SplineSectionKind.CoincidentBoundary)
                {
                    AddEnd(section, section.Curve.DomainStart, SplineKnotSide.Right);
                    AddEnd(section, section.Curve.DomainEnd, SplineKnotSide.Left);
                }
            if (seeds.Count == 0)
                return;

            var existing = new SplineSurfaceIntersection(_curves.ToArray(), _points.ToArray(), _overlaps.ToArray(), _junctions.ToArray(), _trimCharts);
            var result = RefineContactIntersection(first, firstDomain, second, secondDomain, existing, seeds.ToArray(),
                tolerance, cancellationToken);
            _curves.Clear();
            _curves.AddRange(result.Curves);
            _junctions.Clear();
            _junctions.AddRange(result.Junctions);
            _points.Clear();
            _points.AddRange(result.Points);

            void AddEnd(SplineSurfaceIntersectionCurve section, double t, SplineKnotSide side)
            {
                var uv = section.FirstParameters.Evaluate(t, side);
                var st = section.SecondParameters.Evaluate(t, side);
                var a = firstDomain.Clamp(new(uv.X, uv.Y));
                var b = secondDomain.Clamp(new(st.X, st.Y));
                if (TryContactNormal(first, firstDomain, a, out var an) && TryContactNormal(second, secondDomain, b, out var bn) &&
                    Math.Abs(an.Dot(bn)) >= Math.Cos(Math.PI / 180))
                    seeds.Add(new(section.Curve.Evaluate(t, side), a, b));
            }
        }

        private void SplitSingularSections(CancellationToken cancellationToken)
        {
            if (ReferenceEquals(first, second))
                return;
            for (var i = _curves.Count - 1; i >= 0; i--)
            {
                if (FindSingularSectionPieces(first, second, _curves[i], tolerance, cancellationToken) is not { } pieces)
                    continue;
                _curves[i] = pieces[0];
                _curves.InsertRange(i + 1, pieces.AsSpan(1).ToArray());
            }
        }

        private void ResetSectionOutput()
        {
            _segments.Clear();
            _contactCandidates.Clear();
            _curves.Clear();
            _points.Clear();
            _junctions.Clear();
            _overlaps.Clear();
            _overlapPolygons.Clear();
            _trimCharts = null;
        }

        private void ReadSectionJunctions()
        {
            var ends = new List<TangentSectionEnd>();
            foreach (var piece in _curves)
                if (piece.Kind is SplineSectionKind.Crossing or SplineSectionKind.NearTangent)
                {
                    ReadEnd(piece, piece.Curve.DomainStart, SplineKnotSide.Right);
                    ReadEnd(piece, piece.Curve.DomainEnd, SplineKnotSide.Left);
                }
            RegisterJunctions(ends);

            void ReadEnd(SplineSurfaceIntersectionCurve piece, double t, SplineKnotSide side)
            {
                var a = piece.FirstParameters.Evaluate(t, side);
                var b = piece.SecondParameters.Evaluate(t, side);
                var uv = new SectionUvPair(firstDomain.Clamp(new(a.X, a.Y)), secondDomain.Clamp(new(b.X, b.Y)));
                if (!TryContactNormal(first, firstDomain, uv.First, out var aNormal) ||
                    !TryContactNormal(second, secondDomain, uv.Second, out var bNormal) ||
                    Math.Abs(aNormal.Dot(bNormal)) < Math.Cos(Math.PI / 180))
                    return;
                var (point, tangent) = piece.Curve.EvaluateWithDerivative(t, side);
                if (tangent.TryNormalizeDirection(out var direction))
                    ends.Add(new(uv, point, direction));
            }
        }

        private void RegisterJunctions(List<TangentSectionEnd> ends)
        {
            var coincidence = tolerance / 64;
            var sameLine = Math.Cos(Math.PI / 6);
            foreach (var end in ends)
            {
                if (_junctions.Any(node => node.Point.OffsetFrom(end.Point).Length <= coincidence) ||
                    !ends.Any(other => other.Point.OffsetFrom(end.Point).Length <= coincidence &&
                        Math.Abs(other.Direction.Dot(end.Direction)) <= sameLine))
                    continue;
                if (TryRefineTangentContact(first, firstDomain, second, secondDomain, end.Site, tolerance, out var contact) &&
                    contact.Sample.Point.OffsetFrom(end.Point).Length <= coincidence &&
                    ends.Any(other => other.Point.OffsetFrom(contact.Sample.Point).Length <= coincidence &&
                        Math.Abs(other.Direction.Dot(end.Direction)) <= sameLine))
                    _junctions.Add(contact.Sample);
            }
        }

        private readonly record struct TangentSectionEnd(SectionUvPair Site, Point3d Point, Vector3d Direction);

        private void FitSpan(SectionTraceFit fit, ParameterInterval interval, Func<double, SectionUvPair> read,
            Func<double, (Vector2d First, Vector2d Second)>? derivative = null, double duration = 1)
        {
            var mid = read(.5);
            var a = SectionPatch.At(first, firstDomain, mid.First, _origin);
            var b = SectionPatch.At(second, secondDomain, mid.Second, _origin);
            fit.FitPatch(a, b, interval, f =>
            {
                var uv = read(f);
                return new(a.Active.Clamp(SnapToSplineKnots(first, firstDomain, uv.First)),
                    b.Active.Clamp(SnapToSplineKnots(second, secondDomain, uv.Second)));
            }, monotoneU: false, derivative, duration, maximumDepth: derivative is null ? 24 : 18,
                maximumAcceptedSpans: derivative is null ? int.MaxValue : 256);
        }

        private static Point2d SnapToSplineKnots(BSplineSurface surface, Bounds2d domain, Point2d uv) =>
            new(Snap(surface.KnotsU, domain.U, uv.X), Snap(surface.KnotsV, domain.V, uv.Y));

        private static double Snap(ReadOnlySpan<double> knots, ParameterInterval range, double value)
        {
            var closest = range.Clamp(value);
            var radius = AngularRoundoff * Math.Max(range.Length, range.MaximumMagnitude);
            foreach (var knot in knots)
            {
                if (!range.Contains(knot))
                    continue;
                var distance = Math.Abs(knot - value);
                if (distance <= radius)
                {
                    radius = distance;
                    closest = knot;
                }
            }
            return closest;
        }

        private void AddFit(SectionTraceFit fit, SplineSectionKind kind)
        {
            var curve = fit.Build();
            _curves.Add(new(curve.Curve, curve.First, curve.Second, curve.FirstBound, curve.SecondBound, kind));
        }

        private void AddContact(SectionUvPair uv)
        {
            var a = first.Evaluate(uv.First.X, uv.First.Y);
            var b = second.Evaluate(uv.Second.X, uv.Second.Y);
            if (a.OffsetFrom(b).Length > tolerance)
                throw new ArithmeticException("An isolated spline contact cannot be lifted within tolerance.");
            foreach (var point in _points)
            {
                if (point.Point.OffsetFrom(a).Length > tolerance / 64)
                    continue;
                _contactIdentity ??= new(first, firstDomain, second, secondDomain, default);
                if (_contactIdentity.Compare(new(point.FirstParameters, point.SecondParameters), uv) != false)
                    return;
            }
            _points.Add(new(a, uv.First, uv.Second));
        }

        private bool IsTangent(SectionUvPair uv)
        {
            var a = first.EvaluateWithDerivatives(uv.First.X, uv.First.Y);
            var b = second.EvaluateWithDerivatives(uv.Second.X, uv.Second.Y);
            return a.DerivativeU.Cross(a.DerivativeV).TryNormalizeDirection(out var n) &&
                b.DerivativeU.Cross(b.DerivativeV).TryNormalizeDirection(out var m) && n.Cross(m).Length <= 1e-8;
        }

        private static ParameterInterval[] SplitAtKnots(ReadOnlySpan<double> knots, ParameterInterval range)
        {
            var intervals = new List<ParameterInterval>();
            var previous = range.Min;
            foreach (var knot in knots)
                if (knot > previous && knot < range.Max)
                {
                    intervals.Add(new(previous, knot));
                    previous = knot;
                }
            intervals.Add(new(previous, range.Max));
            return intervals.ToArray();
        }
    }
}
