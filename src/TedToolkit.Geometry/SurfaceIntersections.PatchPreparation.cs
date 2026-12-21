// Adapts SolidCore's crates/ssi/src/patch.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>A Bézier cell with the continuation information used to trace across its upper edges.</summary>
/// <param name="Surface">The nominal Bézier cell in the source chart's coordinates.</param>
/// <param name="ContinuesAfterU">Whether the chart continues after the upper U edge, including across a seam.</param>
/// <param name="ContinuesAfterV">Whether the chart continues after the upper V edge, including across a seam.</param>
public readonly partial record struct SplineIntersectionBezierPiece(BSplineSurface Surface, bool ContinuesAfterU, bool ContinuesAfterV);

/// <summary>A bounded spline chart decomposed for surface intersection.</summary>
public sealed partial class PreparedSplineIntersectionPatch
{
    internal PreparedSplineIntersectionPatch(BSplineSurface surface, BSplineSurface sourceSurface, SplineIntersectionBezierPiece[] pieces,
        SurfaceSeamDirections closedDirections, SurfaceBoundarySides collapsedSides, ISurface3d? analyticSupport,
        SurfaceSplineForm? analyticForm, HomogeneousBSplineSurface? homogeneousSource)
    {
        Surface = surface;
        SourceSurface = sourceSurface;
        HomogeneousSource = homogeneousSource;
        Pieces = pieces;
        ClosedDirections = closedDirections;
        CollapsedSides = collapsedSides;
        AnalyticSupport = analyticSupport;
        AnalyticForm = analyticForm;
        var hull = pieces[0].ReadIntersectionHull();
        foreach (var piece in pieces.AsSpan(1))
        {
            var other = piece.ReadIntersectionHull();
            hull = hull.Include(other.Min).Include(other.Max);
        }
        IntersectionHull = hull;
        _size = hull.Size.Length;
    }

    /// <summary>Gets the nominal spline over the applied UV rectangle.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the cells in increasing V span order, with U varying fastest.</summary>
    public ReadOnlyMemory<SplineIntersectionBezierPiece> Pieces { get; }

    /// <summary>Gets the directions whose opposing control rows and weights agree.</summary>
    public SurfaceSeamDirections ClosedDirections { get; }

    /// <summary>Gets the boundary sides whose controls collapse to a point.</summary>
    public SurfaceBoundarySides CollapsedSides { get; }

    /// <summary>Gets the authored analytic support when the chart was prepared from an analytic definition.</summary>
    public ISurface3d? AnalyticSupport { get; }

    internal SurfaceSplineForm? AnalyticForm { get; }
    internal BSplineSurface SourceSurface { get; }
    internal HomogeneousBSplineSurface? HomogeneousSource { get; }
    internal Bounds3d IntersectionHull { get; }

    internal Point3d EvaluateIntersectionSource(Point2d uv)
    {
        var bounds = Surface.ActiveSurfaceBounds;
        var sideU = uv.X == bounds.Max.X ? SplineKnotSide.Left : SplineKnotSide.Right;
        var sideV = uv.Y == bounds.Max.Y ? SplineKnotSide.Left : SplineKnotSide.Right;
        if (HomogeneousSource is { } homogeneous)
            return homogeneous.EvaluateDerivatives(uv.X, uv.Y, 0, Span<Vector3d>.Empty, sideU, sideV);
        return SourceSurface.HasInteriorBreaks && (sideU == SplineKnotSide.Left || sideV == SplineKnotSide.Left)
            ? SourceSurface.EvaluateDerivatives(uv.X, uv.Y, 0, Span<Vector3d>.Empty, sideU, sideV)
            : SourceSurface.Evaluate(uv.X, uv.Y);
    }
}

public static partial class SurfaceIntersections
{
    /// <summary>Prepares an exact spline chart and its Bézier cells for surface intersection.</summary>
    /// <param name="surface">The polynomial or positive-weight rational surface.</param>
    /// <param name="domain">The positive-area working rectangle in the original chart, or null to use the full domain.</param>
    /// <returns>The bounded chart, its boundary classification, and its cells with continuation information.</returns>
    /// <remarks>
    /// The requested rectangle is intersected with the active chart and cuts within 10^-12 of an axis length from its
    /// natural edge keep that edge. The nominal control net is clamped before boundary classification. Each cell retains
    /// its original UV coordinates and an independent enclosure from the unprojected source for intersection tests.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The working rectangle has no positive-area overlap with the active chart.</exception>
    /// <exception cref="ArithmeticException">The restricted or decomposed net cannot be represented.</exception>
    public static PreparedSplineIntersectionPatch PrepareSplineIntersectionPatch(BSplineSurface surface, Bounds2d? domain = null) =>
        PrepareSplineIntersectionPatchCore(surface, domain, null, null);

    /// <summary>Prepares an affine plane chart and retains its analytic equation for implicit intersection.</summary>
    /// <param name="plane">The exact plane and its parameter axes.</param>
    /// <param name="domain">The working rectangle in the plane's original parameters.</param>
    /// <returns>The prepared spline chart over that rectangle.</returns>
    /// <exception cref="ArgumentNullException">The plane is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The rectangle is degenerate or invalid.</exception>
    /// <exception cref="ArithmeticException">The plane chart cannot be represented.</exception>
    public static PreparedSplineIntersectionPatch PrepareAnalyticIntersectionPatch(PlanarSurface3d plane, Bounds2d domain)
    {
        ArgumentNullException.ThrowIfNull(plane);
        return PrepareSplineIntersectionPatchCore(plane.CreatePatch(domain), null, plane, null);
    }

    /// <summary>Prepares the modeled rectangle of an exact radial spline form for implicit intersection.</summary>
    /// <param name="form">A cylinder, cone, sphere, or torus form.</param>
    /// <returns>The prepared chart with the form's spline parameters and analytic equation.</returns>
    /// <exception cref="ArgumentNullException">The form is null.</exception>
    /// <exception cref="ArgumentException">The form has no supported analytic equation.</exception>
    /// <exception cref="ArithmeticException">The working rectangle cannot be represented.</exception>
    public static PreparedSplineIntersectionPatch PrepareAnalyticIntersectionPatch(SurfaceSplineForm form)
    {
        ArgumentNullException.ThrowIfNull(form);
        ISurface3d support = form.Label switch
        {
            CylinderFaceLabel cylinder => new CylinderSurface3d(cylinder.Frame, cylinder.Radius),
            ConeFaceLabel cone => new ConeSurface3d(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians),
            SphereFaceLabel sphere => new SphereSurface3d(sphere.Frame, sphere.Radius),
            TorusFaceLabel torus => new ToroidalSurface3d(torus.Frame, torus.MajorRadius, torus.MinorRadius),
            _ => throw new ArgumentException("The form requires a cylinder, cone, sphere, or torus equation.", nameof(form)),
        };
        return PrepareSplineIntersectionPatchCore(form.Spline, form.ModeledDomain, support, form);
    }

    internal static PreparedSplineIntersectionPatch PrepareSplineIntersectionPatchCore(BSplineSurface surface, Bounds2d? domain,
        ISurface3d? analyticSupport, SurfaceSplineForm? analyticForm)
    {
        ArgumentNullException.ThrowIfNull(surface);
        var applied = ApplySplineIntersectionDomain(surface.ActiveSurfaceBounds, Math.Max(surface.DegreeU, surface.DegreeV),
            domain ?? surface.ActiveSurfaceBounds);
        return PrepareAppliedIntersectionPatch(surface.Extract(applied), surface, surface.ReadIntersectionControlProof,
            analyticSupport, analyticForm, null);
    }

    private static PreparedSplineIntersectionPatch PrepareAppliedIntersectionPatch(BSplineSurface surface, BSplineSurface source,
        Func<Bounds2d, SplineIntersectionControlProof> readProof, ISurface3d? analyticSupport, SurfaceSplineForm? analyticForm,
        HomogeneousBSplineSurface? homogeneousSource)
    {
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        var width = surface.ControlPointCountU;
        var height = surface.ControlPointCountV;
        var low = points[0];
        var high = low;
        foreach (var point in points[1..])
        {
            low = new(Math.Min(low.X, point.X), Math.Min(low.Y, point.Y), Math.Min(low.Z, point.Z));
            high = new(Math.Max(high.X, point.X), Math.Max(high.Y, point.Y), Math.Max(high.Z, point.Z));
        }
        var tolerance = Math.Max(1e-12 * high.X - 1e-12 * low.X,
            Math.Max(1e-12 * high.Y - 1e-12 * low.Y, 1e-12 * high.Z - 1e-12 * low.Z));
        var closedU = SeamRowsMatch(points, weights, 0, (width - 1) * height, 1, height, tolerance);
        var closedV = SeamRowsMatch(points, weights, 0, height - 1, height, width, tolerance);
        var closure = (closedU ? SurfaceSeamDirections.U : SurfaceSeamDirections.None) |
            (closedV ? SurfaceSeamDirections.V : SurfaceSeamDirections.None);
        var collapsed = SurfaceBoundarySides.None;
        if (IsCollapsedIntersectionRow(points, 0, 1, height))
            collapsed |= SurfaceBoundarySides.MinimumU;
        if (IsCollapsedIntersectionRow(points, (width - 1) * height, 1, height))
            collapsed |= SurfaceBoundarySides.MaximumU;
        if (IsCollapsedIntersectionRow(points, 0, height, width))
            collapsed |= SurfaceBoundarySides.MinimumV;
        if (IsCollapsedIntersectionRow(points, height - 1, height, width))
            collapsed |= SurfaceBoundarySides.MaximumV;

        var grid = surface.DecomposeToBezierPatches();
        var countU = grid.GetLength(0);
        var countV = grid.GetLength(1);
        var pieces = new SplineIntersectionBezierPiece[grid.Length];
        for (var v = 0; v < countV; v++)
        for (var u = 0; u < countU; u++)
        {
            var cell = grid[u, v];
            pieces[v * countU + u] = new(cell, u + 1 < countU || closedU, v + 1 < countV || closedV,
                readProof(cell.ActiveSurfaceBounds));
        }

        return new(surface, source, pieces, closure, collapsed, analyticSupport, analyticForm, homogeneousSource);
    }

    private static Bounds2d ApplySplineIntersectionDomain(Bounds2d natural, int maximumDegree, Bounds2d domain)
    {
        var lowerU = Math.Max(domain.Min.X, natural.Min.X);
        var upperU = Math.Min(domain.Max.X, natural.Max.X);
        var lowerV = Math.Max(domain.Min.Y, natural.Min.Y);
        var upperV = Math.Min(domain.Max.Y, natural.Max.Y);
        if (!(lowerU < upperU && lowerV < upperV))
            throw new ArgumentOutOfRangeException(nameof(domain), "The working rectangle is outside the active spline chart.");

        var u = ApplyAxis(lowerU, upperU, natural.U);
        var v = ApplyAxis(lowerV, upperV, natural.V);
        var applied = new Bounds2d(u, v);
        if (applied != natural && maximumDegree > 17)
            throw new ArithmeticException("The spline intersection restriction exceeds the kernel split degree limit.");
        return applied;

        static ParameterInterval ApplyAxis(double lower, double upper, ParameterInterval natural)
        {
            var tolerance = 1e-12 * (natural.Max - natural.Min);
            return new(lower > natural.Min + tolerance ? lower : natural.Min,
                upper < natural.Max - tolerance ? upper : natural.Max);
        }
    }

    private static bool SeamRowsMatch(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        int first, int last, int stride, int count, double tolerance)
    {
        for (var i = 0; i < count; i++, first += stride, last += stride)
        {
            if (!(points[first].OffsetFrom(points[last]).MaximumMagnitude <= tolerance) ||
                !weights.IsEmpty && Math.Abs(weights[first] - weights[last]) > 1e-12 * weights[first])
                return false;
        }
        return true;
    }

    internal static bool IsCollapsedIntersectionRow(ReadOnlySpan<Point3d> points, int start, int stride, int count)
    {
        var previous = points[start];
        for (var i = 1; i < count; i++)
        {
            var point = points[start + i * stride];
            if (!Coincident(point.X, previous.X) || !Coincident(point.Y, previous.Y) || !Coincident(point.Z, previous.Z))
                return false;
            previous = point;
        }
        return true;

        static bool Coincident(double point, double previous) => Math.Abs(point - previous) <= 1e-12 * (1 + Math.Abs(previous));
    }
}
