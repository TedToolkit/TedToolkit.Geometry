// Adapts the conical chamfer and tangent end of SolidCore's blend/fillet_geom/tangent_end_rib.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    internal static ConePlaneIntersectionCurve FitInnerTangentConeEnd(ConeFaceLabel cone, Bounds2d domain,
        PlanarSurface3d plane, bool atStart, double tolerance)
    {
        var slope = Math.Tan(cone.HalfAngleRadians);
        var inner = cone.RadiusAtOrigin;
        var height = slope > 0 ? domain.V.Max : domain.V.Min;
        var increase = slope * height;
        var reach = Math.Sqrt(increase) * Math.Sqrt(2 * inner + increase);
        var sweep = Math.Atan2(reach, inner);
        if (!(inner > 0 && sweep > 0 && sweep < domain.Width))
            throw new ArithmeticException("The conical end does not fit the available sweep.");

        // For C = cos(angle - corner), the section of the cone by the
        // tangent plane has radius inner / C and height (inner / C - inner) / slope.
        var corner = atStart ? 0 : domain.U.Max;
        var (sin, cos) = PlanarConic.SinCos(corner);
        var denominator = new SectionHarmonic(0, slope * cos, slope * sin);
        var numerator = new SectionHarmonic(inner, -inner * cos, -inner * sin);
        var other = corner + (atStart ? sweep : -sweep);
        var interval = new ParameterInterval(ConicSplineForm.ParameterAtAngle(corner), ConicSplineForm.ParameterAtAngle(other));
        if (!ConicSplineForm.CreateUnitQuarterArcs(0, 4).TryToBSplineCurve(out var ring))
            throw new ArithmeticException("The conical end's angular form cannot be represented.");
        var (curve, trim) = BuildConeConic(ring.Extract(interval), cone.Frame, cone.Frame.Origin, 0, denominator, numerator, slope * inner);
        var (onPlane, bound) = ProjectSectionToPlane(plane, curve, tolerance);
        return new(curve, trim, onPlane, bound, false);
    }
}
