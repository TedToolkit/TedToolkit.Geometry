namespace TedToolkit.Geometry;

/// <summary>An exact spatial intersection arc and its two parameter curves on the same interval.</summary>
/// <param name="Curve">The exact rational spline describing the spatial arc.</param>
/// <param name="SphereParameters">The UV curve on the result's rational sphere support.</param>
/// <param name="PlaneParameters">The UV curve in the caller's affine plane coordinates.</param>
/// <param name="LiftDeviationBound">The enclosed model-space distance between either lift and the spatial spline.</param>
public sealed record SpherePlaneIntersectionArc(BSplineCurve Curve, BSplineCurve SphereParameters,
    BSplineCurve PlaneParameters, double LiftDeviationBound);

/// <summary>The intersection of a bounded sphere chart and a bounded affine plane.</summary>
public sealed class SpherePlaneIntersection
{
    private readonly SpherePlaneIntersectionArc[] _arcs;
    private readonly SurfaceIntersectionSample[] _points;

    internal SpherePlaneIntersection(SurfaceSplineForm sphere, SpherePlaneIntersectionArc[] arcs, SurfaceIntersectionSample[] points)
    {
        Sphere = sphere;
        _arcs = arcs;
        _points = points;
    }

    /// <summary>Gets the rational sphere chart in which the result's first parameters are expressed.</summary>
    public SurfaceSplineForm Sphere { get; }

    /// <summary>Gets the nonzero-length pieces. Each full circle is given once unless a chart cut requires more pieces.</summary>
    public ReadOnlySpan<SpherePlaneIntersectionArc> Arcs => _arcs;

    /// <summary>Gets isolated contacts with spline coordinates on the sphere and affine coordinates on the plane.</summary>
    public ReadOnlySpan<SurfaceIntersectionSample> Points => _points;

    internal Circle3d? CircleSupport { get; init; }
}

/// <summary>Finds intersections of bounded surface charts.</summary>
public static partial class SurfaceIntersections
{
    /// <summary>Intersects a spherical patch and a planar rectangle.</summary>
    /// <param name="sphere">The sphere and its angular frame.</param>
    /// <param name="sphereDomain">An increasing longitude interval of at most one turn and a latitude interval within ±π/2, in radians.</param>
    /// <param name="plane">The plane and its affine chart.</param>
    /// <param name="planeDomain">The finite positive-width rectangle in that chart.</param>
    /// <param name="tolerance">The finite positive model-space bound for both parameter-curve lifts.</param>
    /// <returns>The exact spatial arcs and isolated contacts inside both rectangles.</returns>
    /// <remarks>The returned sphere form sets its zero longitude at the supplied lower longitude.
    /// Seam crossings and poles delimit pieces. Arc parameters agree across each triple of curves.
    /// A circle whose radius is at most the tolerance, or a near tangency within the tolerance, is represented by a contact point on the plane.</remarks>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A chart or a parameter-curve lift cannot be represented within tolerance.</exception>
    public static SpherePlaneIntersection IntersectSpherePlane(SphereSurface3d sphere, Bounds2d sphereDomain,
        PlanarSurface3d plane, Bounds2d planeDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(sphere);
        ArgumentNullException.ThrowIfNull(plane);
        ValidateSphereDomain(sphereDomain, nameof(sphereDomain));
        if (!(planeDomain.Width > 0 && double.IsFinite(planeDomain.Width) &&
              planeDomain.Height > 0 && double.IsFinite(planeDomain.Height)))
            throw new ArgumentOutOfRangeException(nameof(planeDomain));
        ValidateSectionTolerance(tolerance);
        return IntersectSpherePlaneCore(sphere, sphereDomain, plane, planeDomain, tolerance);
    }

    private static void ValidateSphereDomain(Bounds2d domain, string parameterName)
    {
        if (!(domain.Width > 0 && domain.Width <= Math.Tau * (1 + AngularRoundoff) &&
              domain.Height > 0 && domain.V.Min >= -Math.PI / 2 && domain.V.Max <= Math.PI / 2))
            throw new ArgumentOutOfRangeException(parameterName);
    }

    private static void ValidateSectionTolerance(double tolerance)
    {
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
    }
}
