using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Certifies that a portable curve interval clears a portable analytic surface's tolerance band.</summary>
    /// <param name="curve">A spatial curve record.</param>
    /// <param name="range">The finite closed interval in the curve record's parameter chart.</param>
    /// <param name="surface">A plane, cylinder, or sphere record.</param>
    /// <param name="tolerance">The larger of the applicable local and contact tolerances.</param>
    /// <returns>True when the whole curve interval clears the band.</returns>
    /// <exception cref="ArgumentNullException">The curve or surface is null.</exception>
    /// <exception cref="ArgumentException">A record contains invalid geometry.</exception>
    public static bool ProvesClearOfSurfaceBand(CurveRecord curve, ParameterInterval range, SurfaceRecord surface, double tolerance) =>
        CurveConverter.ToKernel(curve).ProvesClearOfSurfaceBand(range, SurfaceConverter.ToKernel(surface), tolerance);

    /// <summary>Certifies that a portable point clears a portable analytic surface's tolerance band.</summary>
    /// <param name="point">The finite model-space coordinate.</param>
    /// <param name="surface">A plane, cylinder, or sphere record.</param>
    /// <param name="tolerance">The larger of the applicable local and contact tolerances.</param>
    /// <returns>True when the point clears the band.</returns>
    /// <exception cref="ArgumentNullException">The surface is null.</exception>
    /// <exception cref="ArgumentException">The surface record contains invalid geometry.</exception>
    public static bool ProvesClearOfSurfaceBand(Coordinate3 point, SurfaceRecord surface, double tolerance) =>
        new Point3d(point.X, point.Y, point.Z).ProvesClearOfSurfaceBand(SurfaceConverter.ToKernel(surface), tolerance);

    /// <summary>Certifies that two portable curve intervals are separated beyond the supplied tolerance.</summary>
    /// <param name="first">The first spatial curve record.</param>
    /// <param name="firstRange">The finite closed interval in the first curve's parameter chart.</param>
    /// <param name="second">The second spatial curve record.</param>
    /// <param name="secondRange">The finite closed interval in the second curve's parameter chart.</param>
    /// <param name="tolerance">The larger of the applicable local and contact tolerances.</param>
    /// <returns>True when the two curve intervals are provably separate.</returns>
    /// <exception cref="ArgumentNullException">Either curve is null.</exception>
    /// <exception cref="ArgumentException">A curve record contains invalid geometry.</exception>
    public static bool ProvesSeparation(CurveRecord first, ParameterInterval firstRange,
        CurveRecord second, ParameterInterval secondRange, double tolerance) =>
        CurveConverter.ToKernel(first).ProvesSeparationFrom(firstRange, CurveConverter.ToKernel(second), secondRange, tolerance);

    /// <summary>Certifies that a portable curve interval and a fixed point are separated beyond the supplied tolerance.</summary>
    /// <param name="curve">A spatial curve record.</param>
    /// <param name="range">The finite closed interval in the curve's parameter chart.</param>
    /// <param name="point">The finite model-space coordinate.</param>
    /// <param name="tolerance">The larger of the applicable local and contact tolerances.</param>
    /// <returns>True when the curve interval and point are provably separate.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The curve record contains invalid geometry.</exception>
    public static bool ProvesSeparation(CurveRecord curve, ParameterInterval range, Coordinate3 point, double tolerance) =>
        CurveConverter.ToKernel(curve).ProvesSeparationFrom(range, new Point3d(point.X, point.Y, point.Z), tolerance);
}
