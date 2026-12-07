// Follows the bounded generator intersection in SolidCore's surface/surf_of_extrusion/p2.rs.
namespace TedToolkit.Geometry;

/// <summary>The section of two bounded extrusions and the parameter maps for its two inputs.</summary>
public sealed class ExtrusionPairIntersection
{
    internal ExtrusionPairIntersection(LinearExtrusionSplineForm first, LinearExtrusionSplineForm second,
        SplineSurfaceIntersection section)
    {
        First = first;
        Second = second;
        Section = section;
    }

    /// <summary>Gets the first extrusion's spline and its original parameter map.</summary>
    public LinearExtrusionSplineForm First { get; }

    /// <summary>Gets the second extrusion's spline and its original parameter map.</summary>
    public LinearExtrusionSplineForm Second { get; }

    /// <summary>Gets the intersection with UV data in each input's spline coordinates.</summary>
    public SplineSurfaceIntersection Section { get; }
}

public static partial class SurfaceIntersections
{
    /// <summary>Intersects two linear extrusions within their original parameter rectangles.</summary>
    /// <param name="first">The first extrusion.</param>
    /// <param name="firstDomain">The first profile and translation intervals.</param>
    /// <param name="second">The second extrusion.</param>
    /// <param name="secondDomain">The second profile and translation intervals.</param>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <returns>The curves, contacts, and common regions with maps back to the original parameters.</returns>
    /// <exception cref="ArgumentNullException">Either extrusion is null.</exception>
    /// <exception cref="ArgumentException">A profile has an interior position break.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A rectangle or tolerance is invalid.</exception>
    /// <exception cref="NotSupportedException">A profile has no supported exact spline form.</exception>
    /// <exception cref="ArithmeticException">A form, section, or lift cannot be resolved at the available precision.</exception>
    public static ExtrusionPairIntersection IntersectExtrusions(LinearExtrusionSurface3d first, Bounds2d firstDomain,
        LinearExtrusionSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        return IntersectExtrusions(first.ToMappedSplineForm(firstDomain), second.ToMappedSplineForm(secondDomain), tolerance);
    }

    /// <summary>Intersects two previously mapped extrusions over their full spline rectangles.</summary>
    /// <param name="first">The first exact spline form, in either axis order.</param>
    /// <param name="second">The second exact spline form, in either axis order.</param>
    /// <param name="tolerance">The finite positive model-space tolerance.</param>
    /// <returns>The section and the same two input maps. Convert evaluated UV points with
    /// <see cref="LinearExtrusionSplineForm.ToAnalyticParameters"/> to recover original parameters.</returns>
    /// <exception cref="ArgumentNullException">Either form is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section or lift cannot be resolved at the available precision.</exception>
    public static ExtrusionPairIntersection IntersectExtrusions(LinearExtrusionSplineForm first,
        LinearExtrusionSplineForm second, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        return new(first, second, IntersectSplines(first.Spline, first.SplineDomain, second.Spline, second.SplineDomain, tolerance));
    }
}
