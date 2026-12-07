// Adapts classify_ball_on_collapsed_offset and ball_triangle_fillet_geom_parts in SolidCore. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A stationary rolling-ball round with a great-circle contact and a point contact.</summary>
public sealed class PointRoundPatch
{
    internal PointRoundPatch(BSplineSurface surface, BallPatchLabel ball, bool arcOnFirstSupport)
    {
        Surface = surface;
        Ball = ball;
        ArcOnFirstSupport = arcOnFirstSupport;
    }

    /// <summary>Gets the rational triangle on a unit UV square. V runs from the first support to the second.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the center and radius of the stationary ball.</summary>
    public BallPatchLabel Ball { get; }

    /// <summary>Gets whether the curved rail lies on the first support.</summary>
    public bool ArcOnFirstSupport { get; }

    /// <summary>Gets the isolated point of contact on the regular support.</summary>
    public Point3d Pole => Surface.Evaluate(0, ArcOnFirstSupport ? 1 : 0);

    /// <summary>Gets the great-circle arc of contact on the support whose offset collapsed.</summary>
    public BSplineCurve CreateContactArc() => Surface.CreateIsoCurveAtV(ArcOnFirstSupport ? 0 : 1);

    /// <summary>Creates an open B-rep sheet with three spatial edges and a collapsed trim at the pole.</summary>
    public Brep ToBrep() => BrepPrimitives.CreateSphericalTriangleSheet(Surface, Ball, poleAtEnd: ArcOnFirstSupport);
}

public static partial class ExactRoundBuilder
{
    /// <summary>Builds the spherical round where a collapsed offset line or circle crosses another offset support.</summary>
    /// <param name="first">The first oriented support with its signed ball offset.</param>
    /// <param name="second">The other support with a signed offset of the same magnitude.</param>
    /// <param name="centerHint">A point within tolerance of the intended ball center.</param>
    /// <param name="startContact">The start of the contact arc on the collapsed support.</param>
    /// <param name="endContact">The end of the contact arc on the collapsed support.</param>
    /// <param name="patch">The exact patch and its contact data on success.</param>
    /// <param name="tolerance">The finite positive distance tolerance for locating the center and the contact arc.</param>
    /// <remarks>
    /// One support is an inward-offset cylinder or ring torus whose offset collapses to its axis or center circle.
    /// The other is a plane, sphere, cylinder or cone with a regular offset.
    /// </remarks>
    /// <returns>False if the offsets have no transversal crossing near the hint or the contacts cannot bound one triangular patch.</returns>
    /// <exception cref="ArgumentNullException">A support surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite.</exception>
    /// <exception cref="ArgumentException">A point is nonfinite or the offsets do not describe one positive finite radius.</exception>
    public static bool TryCreatePointRound(RollingBallSupport first, RollingBallSupport second, Point3d centerHint,
        Point3d startContact, Point3d endContact, [NotNullWhen(true)] out PointRoundPatch? patch, double tolerance = 1e-8)
    {
        var radius = ValidateRoundOffsets(first, second, tolerance);
        if (!centerHint.IsFinite || !startContact.IsFinite || !endContact.IsFinite)
            throw new ArgumentException("The center and contact hints must be finite.");
        patch = null;
        if (!TryReadRevolvedSupport(first.Surface, out var a) || !TryReadRevolvedSupport(second.Surface, out var b))
            return false;
        var aCollapses = OffsetCollapsesToCurve(a, first.SignedOffset, tolerance);
        var bCollapses = OffsetCollapsesToCurve(b, second.SignedOffset, tolerance);
        if (aCollapses == bCollapses)
            return false;

        var collapsed = aCollapses ? a : b;
        var regular = aCollapses ? b : a;
        var offset = aCollapses ? second.SignedOffset : first.SignedOffset;
        if (regular.Kind == BlendSupportKind.Torus ||
            (regular.Kind is BlendSupportKind.Cylinder or BlendSupportKind.Sphere && !(regular.Radius + offset > tolerance)) ||
            !TryReadCrossing(collapsed, regular, offset, centerHint, tolerance, out var center, out var normal, out var tangent))
            return false;

        var pole = normal.Scale(-Math.Sign(offset));
        if (regular.Kind == BlendSupportKind.Cone)
        {
            var contact = center.Along(pole, radius).OffsetFrom(regular.Origin);
            if (!(regular.Radius + Math.Tan(regular.Additional) * contact.Dot(regular.Axis) > tolerance))
                return false;
        }
        if (!TryReadEnd(startContact, out var start) || !TryReadEnd(endContact, out var end) ||
            !BSplineSurface.TryCreateSphericalTriangle(center, radius, pole, start, end, out var triangle))
            return false;
        patch = new(aCollapses ? triangle.ReverseV() : triangle, new(center, radius), aCollapses);
        return true;

        bool TryReadEnd(Point3d point, out Vector3d radial)
        {
            radial = default;
            var delta = point.OffsetFrom(center);
            var axial = delta.Dot(tangent);
            return Math.Abs(delta.Length - radius) <= tolerance && Math.Abs(axial) <= tolerance &&
                delta.Subtract(tangent.Scale(axial)).TryNormalizeDirection(out radial);
        }
    }

    private static bool OffsetCollapsesToCurve(RevolvedSupport support, double distance, double tolerance) =>
        distance < 0 && support.Kind switch
        {
            BlendSupportKind.Cylinder => Math.Abs(support.Radius + distance) <= tolerance,
            BlendSupportKind.Torus => Math.Abs(support.Additional + distance) <= tolerance,
            _ => false,
        };

    private static bool TryReadCrossing(RevolvedSupport collapsed, RevolvedSupport regular, double offset, Point3d hint,
        double tolerance, out Point3d center, out Vector3d normal, out Vector3d tangent)
    {
        center = default;
        normal = tangent = default;
        var delta = hint.OffsetFrom(collapsed.Origin);
        var axial = delta.Dot(collapsed.Axis);
        var circle = collapsed.Kind == BlendSupportKind.Torus;
        if (!(circle ? delta.Subtract(collapsed.Axis.Scale(axial)).TryNormalizeDirection(out var radial) :
                collapsed.Axis.TryNormalizeDirection(out radial)))
            return false;
        var anchor = circle ? collapsed.Origin : collapsed.Origin.Along(collapsed.Axis, axial);
        var across = collapsed.Axis.Cross(radial);
        var reach = Math.Max(Math.Abs(offset), delta.Length);
        if (regular.Kind != BlendSupportKind.Plane)
            reach = Math.Max(reach, hint.OffsetFrom(regular.Origin).Length);
        var angular = tolerance / Math.Max(tolerance, reach);
        var s = 0d;
        for (var i = 0; i < 50; i++)
        {
            var (sin, cos) = Math.SinCos(s);
            center = circle
                ? anchor.Along(radial.Scale(cos).Add(across.Scale(sin)), collapsed.Radius)
                : anchor.Along(radial, s);
            tangent = circle ? across.Scale(cos).Subtract(radial.Scale(sin)) : radial;
            if (!TryReadSignedDistance(regular, center, out var distance, out normal))
                return false;
            var slope = tangent.Dot(normal);
            if (!(Math.Abs(slope) > angular))
                return false;
            var residual = distance - offset;
            var correction = residual / (circle ? slope * collapsed.Radius : slope);
            if (!double.IsFinite(correction))
                return false;
            if (Math.Abs(correction) <= 1e-12 * (1 + Math.Abs(s)) && Math.Abs(residual) <= tolerance)
                return center.OffsetFrom(hint).Length <= tolerance;
            s -= correction;
        }
        return false;
    }

    private static bool TryReadSignedDistance(RevolvedSupport support, Point3d point, out double distance, out Vector3d normal)
    {
        distance = 0;
        normal = support.Axis;
        if (!point.IsFinite)
            return false;
        var offset = point.OffsetFrom(support.Origin);
        if (support.Kind == BlendSupportKind.Sphere)
        {
            distance = offset.Length - support.Radius;
            return double.IsFinite(distance) && offset.TryNormalizeDirection(out normal);
        }
        var height = offset.Dot(support.Axis);
        if (support.Kind == BlendSupportKind.Plane)
        {
            distance = height;
            return double.IsFinite(distance);
        }
        var radial = offset.Subtract(support.Axis.Scale(height));
        if (!radial.TryNormalizeDirection(out normal))
            return false;
        var (sin, cos) = support.Kind == BlendSupportKind.Cone ? Math.SinCos(support.Additional) : (0d, 1d);
        distance = (radial.Length - support.Radius) * cos - height * sin;
        normal = normal.Scale(cos).Subtract(support.Axis.Scale(sin));
        return double.IsFinite(distance);
    }
}
