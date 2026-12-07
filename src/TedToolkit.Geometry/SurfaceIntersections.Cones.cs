// Follows the cone pair dispatch in SolidCore's surface/cone/p3.rs and
// the bounded section contract of surface/surface/p2.rs.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    /// <summary>Intersects a bounded cone nappe with a bounded circular cylinder.</summary>
    /// <param name="cone">The cone with nonnegative radii on its height interval.</param>
    /// <param name="coneDomain">Its angle interval in radians and finite axial interval.</param>
    /// <param name="cylinder">The cylinder.</param>
    /// <param name="cylinderDomain">Its angle interval in radians and finite axial interval.</param>
    /// <param name="tolerance">The finite positive model distance for both lifts.</param>
    /// <returns>Clipped sections and contacts on the rational charts, with the cone first.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectConeCylinder(ConeSurface3d cone, Bounds2d coneDomain,
        CylinderSurface3d cylinder, Bounds2d cylinderDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cone);
        ArgumentNullException.ThrowIfNull(cylinder);
        ValidateSectionTolerance(tolerance);
        return IntersectBoundedCones(new(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians, coneDomain, nameof(coneDomain)),
            new(cylinder.Frame, cylinder.Radius, 0, cylinderDomain, nameof(cylinderDomain)), tolerance);
    }

    /// <summary>Intersects a bounded circular cylinder with a bounded cone nappe.</summary>
    /// <param name="cylinder">The cylinder.</param>
    /// <param name="cylinderDomain">Its angle interval in radians and finite axial interval.</param>
    /// <param name="cone">The cone with nonnegative radii on its height interval.</param>
    /// <param name="coneDomain">Its angle interval in radians and finite axial interval.</param>
    /// <param name="tolerance">The finite positive model distance for both lifts.</param>
    /// <returns>Clipped sections and contacts on the rational charts, with the cylinder first.</returns>
    /// <exception cref="ArgumentNullException">Either surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectCylinderCone(CylinderSurface3d cylinder, Bounds2d cylinderDomain,
        ConeSurface3d cone, Bounds2d coneDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(cylinder);
        ArgumentNullException.ThrowIfNull(cone);
        ValidateSectionTolerance(tolerance);
        return IntersectBoundedCones(new(cylinder.Frame, cylinder.Radius, 0, cylinderDomain, nameof(cylinderDomain)),
            new(cone.Frame, cone.RadiusAtOrigin, cone.HalfAngleRadians, coneDomain, nameof(coneDomain)), tolerance);
    }

    /// <summary>Intersects two bounded circular cone nappes.</summary>
    /// <param name="first">The first cone with nonnegative radii on its height interval.</param>
    /// <param name="firstDomain">Its angle interval in radians and finite axial interval.</param>
    /// <param name="second">The second cone with nonnegative radii on its height interval.</param>
    /// <param name="secondDomain">Its angle interval in radians and finite axial interval.</param>
    /// <param name="tolerance">The finite positive model distance for both lifts.</param>
    /// <returns>Clipped sections, contacts, and common regions on the rational charts.</returns>
    /// <exception cref="ArgumentNullException">Either cone is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A domain or the tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section cannot be represented within tolerance.</exception>
    public static RadialSurfaceIntersection IntersectCones(ConeSurface3d first, Bounds2d firstDomain,
        ConeSurface3d second, Bounds2d secondDomain, double tolerance = 1e-6)
    {
        ArgumentNullException.ThrowIfNull(first);
        ArgumentNullException.ThrowIfNull(second);
        ValidateSectionTolerance(tolerance);
        return IntersectBoundedCones(new(first.Frame, first.RadiusAtOrigin, first.HalfAngleRadians, firstDomain, nameof(firstDomain)),
            new(second.Frame, second.RadiusAtOrigin, second.HalfAngleRadians, secondDomain, nameof(secondDomain)), tolerance);
    }

    private static RadialSurfaceIntersection IntersectBoundedCones(PairChart first, PairChart second, double tolerance)
    {
        var axis = first.Frame.ZAxis;
        var otherAxis = second.Frame.ZAxis;
        var offset = second.Frame.Origin.OffsetFrom(first.Frame.Origin);
        var length = Math.Max(MaximumRadialSize(first), MaximumRadialSize(second));
        var roundoff = Math.Min(tolerance / 8, AngularRoundoff * Math.Max(length, offset.MaximumMagnitude));
        var sine = axis.Cross(otherAxis).Length;
        if (sine <= AngularRoundoff && sine * length <= tolerance / 8 && offset.Cross(axis).Length <= roundoff)
            return new RadialPairSection(first, second, tolerance).Intersect(true);
        return new ConePairTrace(first, second, tolerance, roundoff).Intersect();
    }

    private static double MaximumRadialSize(PairChart chart) =>
        Math.Max(chart.Heights.MaximumMagnitude, Math.Max(chart.Radius(chart.Heights.Min), chart.Radius(chart.Heights.Max)));

    private static double ApexHeight(PairChart chart) => chart.Slope == 0 ? double.NaN : -chart.Radius(0) / chart.Slope;

    private readonly record struct RadialFrameMap(Vector3d Origin, Vector3d X, Vector3d Y, Vector3d Z)
    {
        public RadialFrameMap(Frame3d from, Frame3d to) :
            this(to.ToLocal(from.Origin.OffsetFrom(to.Origin)), to.ToLocal(from.XAxis),
                to.ToLocal(from.YAxis), to.ToLocal(from.ZAxis)) { }

        public Vector3d Direction(Vector3d local) => X.Scale(local.X).Add(Y.Scale(local.Y)).Add(Z.Scale(local.Z));

        public Point3d Point(Point3d local) => Origin.Add(Direction(local.OffsetFrom(default))).AsPoint();
    }
}
