// Adapts the bounded spline-plane intersection contract of SolidCore's surface/surface/p2.rs.

namespace TedToolkit.Geometry;

/// <summary>A section curve and its two parameter curves on a shared interval.</summary>
/// <param name="Curve">The spatial section spline.</param>
/// <param name="SurfaceParameters">The trim in the input surface's original UV coordinates.</param>
/// <param name="PlaneParameters">The trim in the caller's affine plane coordinates.</param>
/// <param name="SurfaceLiftDeviationBound">The enclosed conversion error of the surface lift.</param>
/// <param name="PlaneLiftDeviationBound">The enclosed model-space error of the plane lift.</param>
/// <param name="IsCoincidentBoundary">Whether the curve bounds a coplanar portion of the surface.</param>
public sealed record SplinePlaneIntersectionCurve(BSplineCurve Curve, BSplineCurve SurfaceParameters,
    BSplineCurve PlaneParameters, double SurfaceLiftDeviationBound, double PlaneLiftDeviationBound, bool IsCoincidentBoundary);

/// <summary>The intersection of a bounded tensor-product spline and a plane rectangle.</summary>
public sealed class SplinePlaneIntersection
{
    private readonly SplinePlaneIntersectionCurve[] _curves;
    private readonly SurfaceIntersectionSample[] _points;
    private readonly Bounds2d[] _coincident;

    internal SplinePlaneIntersection(SplinePlaneIntersectionCurve[] curves, SurfaceIntersectionSample[] points, Bounds2d[] coincident,
        bool topologyIsResolved)
    {
        _curves = curves;
        _points = points;
        _coincident = coincident;
        TopologyIsResolved = topologyIsResolved;
    }

    internal bool TopologyIsResolved { get; }

    /// <summary>Gets positive-length sections and the clipped boundaries of coincident portions.</summary>
    public ReadOnlySpan<SplinePlaneIntersectionCurve> Curves => _curves;

    /// <summary>Gets isolated contacts with the source surface and affine plane coordinates.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;

    /// <summary>Gets the source UV knot cells on the plane before clipping to the plane rectangle.</summary>
    public ReadOnlySpan<Bounds2d> CoincidentSurfaceCells => _coincident;
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects a bounded tensor-product spline with an affine plane rectangle.</summary>
    /// <param name="surface">The polynomial or positive-weight rational surface.</param>
    /// <param name="surfaceDomain">A finite positive-area rectangle in the active surface domain.</param>
    /// <param name="plane">The plane with its original affine parameter axes.</param>
    /// <param name="planeDomain">A finite positive-area rectangle in the plane's original coordinates.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for contacts and both lifts.</param>
    /// <returns>Clipped sections, isolated contacts, and coincident knot cells.</returns>
    /// <remarks>Section pieces can end at a critical point. Coincident cells retain
    /// their UV bounds, while the section curves along their boundaries are clipped to both rectangles.</remarks>
    /// <exception cref="ArgumentNullException">Either support is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The section or its lift cannot be resolved at the supplied precision.</exception>
    public static SplinePlaneIntersection IntersectSplinePlane(BSplineSurface surface, Bounds2d surfaceDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(surface);
        ArgumentNullException.ThrowIfNull(plane);
        ValidateSectionTolerance(tolerance);
        surface.ValidateActiveDomain(surfaceDomain, nameof(surfaceDomain));
        if (!(surfaceDomain.Width > 0 && double.IsFinite(surfaceDomain.Width) &&
              surfaceDomain.Height > 0 && double.IsFinite(surfaceDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(surfaceDomain));
        if (!(planeDomain.Width > 0 && double.IsFinite(planeDomain.Width) &&
              planeDomain.Height > 0 && double.IsFinite(planeDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(planeDomain));
        return TrySectionTranslatedLoft(surface, surfaceDomain, plane, planeDomain, tolerance)
            ?? surface.TracePlaneSection(surfaceDomain, plane, planeDomain, tolerance);
    }
}
