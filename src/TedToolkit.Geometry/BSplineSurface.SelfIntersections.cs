namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Intersects distinct traversals of this spline surface.</summary>
    /// <param name="tolerance">The finite positive model-space bound for each returned lift.</param>
    /// <param name="firstDomain">The first search window, or null for the active rectangle.</param>
    /// <param name="secondDomain">The second search window, or null to reuse the first window.</param>
    /// <returns>Sections, contacts, and paired overlap regions with both witnesses in the original parameterization.</returns>
    /// <remarks>Equal-parameter contacts and the surface's own closure are excluded. Each part of a pair of traversals is
    /// reported once when both assignments to the windows are possible.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A window or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The self-intersection or a lift cannot be resolved at the supplied precision.</exception>
    public SplineSurfaceIntersection IntersectSelf(double tolerance = 1e-6, Bounds2d? firstDomain = null, Bounds2d? secondDomain = null) =>
        SurfaceIntersections.IntersectSelf(this, firstDomain ?? ActiveSurfaceBounds, secondDomain ?? firstDomain ?? ActiveSurfaceBounds, tolerance);
}
