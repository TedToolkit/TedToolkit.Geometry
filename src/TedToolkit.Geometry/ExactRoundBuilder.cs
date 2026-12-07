// Adapts the straight spine and cylinder construction in SolidCore's blend/fillet_exact.rs and fillet_solver/p2.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Identifies a support and the side carrying the center of a rolling ball.</summary>
/// <param name="Surface">The oriented support surface.</param>
/// <param name="SignedOffset">The ball radius with a sign along the support's natural normal.</param>
public readonly partial record struct RollingBallSupport(ISurface3d Surface, double SignedOffset)
{
    /// <summary>Prepares an exact spline support for a fixed window of contacts on a revolution.</summary>
    /// <param name="revolution">The source revolution.</param>
    /// <param name="signedOffset">The signed ball radius in the support's spline orientation.</param>
    /// <param name="contactWindow">The finite range of contact parameters inside one available rational spline chart.</param>
    /// <param name="swapParameters">Exchanges the spline axes and expects the window in that order.</param>
    /// <returns>A spline support with the prepared continuation, suitable for exchange with a blend definition.</returns>
    /// <remarks>A positive-width interval inside the prepared chart becomes the corresponding support domain.</remarks>
    /// <exception cref="ArgumentNullException">The revolution is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The window or offset is invalid, or the prepared chart requires wrapping to reach the window.</exception>
    /// <exception cref="NotSupportedException">The revolution has no supported analytic continuation.</exception>
    /// <exception cref="ArithmeticException">The continuation cannot be represented.</exception>
    public static RollingBallSupport FromRevolution(SurfaceOfRevolution3d revolution, double signedOffset,
        Bounds2d contactWindow, bool swapParameters = false)
    {
        ArgumentNullException.ThrowIfNull(revolution);
        var offset = revolution.CreateSplineOffset(signedOffset, swapParameters)
            .PrepareBasisExtension(contactWindow, OffsetBasisExtensionMode.ContinueAnalytically);
        var spline = offset.ExtendedBasis ?? (BSplineSurface)offset.Basis;
        var available = OffsetBasisExtension.Domain(spline);
        if (!available.Contains(contactWindow.Min) || !available.Contains(contactWindow.Max))
            throw new ArgumentOutOfRangeException(nameof(contactWindow), "Use contact coordinates within one prepared spline chart.");
        var u = contactWindow.Width > 0 ? contactWindow.U : available.U;
        var v = contactWindow.Height > 0 ? contactWindow.V : available.V;
        var clip = new Bounds2d(u, v);
        var form = clip == available ? spline : spline.Extract(clip);
        var kind = revolution.LinearSupportKind;
        return new(form, signedOffset)
        {
            SplineGeometry = kind == RollingBallSplineKind.Free ? null :
                new(form, kind, ReadLinearSides(form), kind == RollingBallSplineKind.Cone ? revolution.Frame : null),
        };
    }
}

/// <summary>A constant-radius cylindrical round with its two tangency lines.</summary>
public sealed class StraightRoundPatch
{
    internal StraightRoundPatch(BSplineSurface surface, CylinderSurface3d cylinder, CircularArc3d section,
        LineSegment3d firstRail, LineSegment3d secondRail, LineSegment3d centerline)
    {
        Surface = surface;
        Cylinder = cylinder;
        Section = section;
        FirstRail = firstRail;
        SecondRail = secondRail;
        Centerline = centerline;
    }

    /// <summary>Gets the rational patch with U measured along the spine and V running from the first rail to the second on [0, 1].</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the analytic cylinder containing the patch.</summary>
    public CylinderSurface3d Cylinder { get; }

    /// <summary>Gets the circular section at U equal to zero.</summary>
    public CircularArc3d Section { get; }

    /// <summary>Gets the first support's tangency line in increasing U order.</summary>
    public LineSegment3d FirstRail { get; }

    /// <summary>Gets the second support's tangency line in increasing U order.</summary>
    public LineSegment3d SecondRail { get; }

    /// <summary>Gets the segment traveled by the ball's center in increasing U order.</summary>
    public LineSegment3d Centerline { get; }

    /// <summary>Creates an open B-rep sheet of the rounded patch with its four exact boundary curves.</summary>
    public Brep ToBrep() => BrepPrimitives.CreateRectangularSplineSheet(Surface, new CylinderFaceLabel(Cylinder.Frame, Cylinder.Radius));
}

/// <summary>Constructs exact rolling-ball surface patches and their contact geometry.</summary>
public static partial class ExactRoundBuilder
{
    private const double AngularRoundoff = 7.105427357601002e-15;
    private const double MinimumSectionAngle = 1e-6;

    /// <summary>Builds a constant-radius round whose offset supports meet along a straight spine.</summary>
    /// <param name="first">An oriented plane or circular cylinder and its signed offset.</param>
    /// <param name="second">The other oriented plane or circular cylinder and its signed offset of the same magnitude.</param>
    /// <param name="startHint">A point whose orthogonal projection determines the start of the spine segment.</param>
    /// <param name="endHint">A point whose orthogonal projection determines the end of the spine segment.</param>
    /// <param name="patch">The exact patch and contact lines on success.</param>
    /// <param name="tolerance">The finite positive model-space tolerance for placing the contact lines.</param>
    /// <remarks>
    /// The midpoint of the hints selects the nearest line when the offsets intersect in two lines.
    /// The method uses infinite supports. Both rails retain the order in which the supports were given.
    /// </remarks>
    /// <returns>False if the supports do not give a usable straight spine, contact lines, or circular section below a half turn.</returns>
    /// <exception cref="ArgumentNullException">A support surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite.</exception>
    /// <exception cref="ArgumentException">A hint is nonfinite or the offsets do not describe one positive finite radius.</exception>
    public static bool TryCreateStraightRound(RollingBallSupport first, RollingBallSupport second, Point3d startHint, Point3d endHint,
        [NotNullWhen(true)] out StraightRoundPatch? patch, double tolerance = 1e-8)
    {
        var radius = ValidateRoundOffsets(first, second, tolerance);
        if (!startHint.IsFinite || !endHint.IsFinite)
            throw new ArgumentException("Both centerline hints must be finite.");

        patch = null;
        if (!TryReadSupport(first, out var a) || !TryReadSupport(second, out var b) ||
            !TryLocateStraightRound(a, b, startHint, endHint, radius, tolerance, out var geometry))
            return false;
        var (centerline, firstRail, secondRail, direction, firstRadial, turn, length) = geometry;
        var width = Math.Abs(turn);
        if (!(width > MinimumSectionAngle && width < Math.PI - MinimumSectionAngle) ||
            !Frame3d.TryCreateFromStep(centerline.Start, direction.Scale(Math.Sign(turn)), firstRadial, out var frame))
            return false;

        try
        {
            var arc = new CircularArc3d(new(frame, radius), 0, width);
            var surface = BSplineSurface.CreateParameterizedExtrusion(arc.ToBSplineCurve(), direction, new(0, length)).SwapUV();
            if (!RailMatches(surface, firstRail, 0, tolerance) || !RailMatches(surface, secondRail, 1, tolerance))
                return false;
            var cylinder = new CylinderSurface3d(frame, radius);
            if (!surface.LiesOnAnalyticSupport(cylinder))
                return false;
            patch = new(surface, cylinder, arc, firstRail, secondRail, centerline);
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private static bool TryLocateStraightRound(Support first, Support second, Point3d startHint, Point3d endHint,
        double radius, double tolerance, out StraightRoundGeometry geometry)
    {
        geometry = default;
        if (!TryReadSpine(first, second, startHint.Midpoint(endHint), out var spine))
            return false;
        var axial = endHint.OffsetFrom(startHint).Dot(spine.Direction);
        var length = Math.Abs(axial);
        if (!(length > 1e-6 * Math.Max(1, radius) && double.IsFinite(length)))
            return false;
        var direction = spine.Direction.Scale(Math.Sign(axial));
        var start = spine.Origin.Along(spine.Direction, startHint.OffsetFrom(spine.Origin).Dot(spine.Direction));
        var end = start.Along(direction, length);
        if (!TryReadRail(first, start, end, direction, tolerance, out var firstRail, out var firstRadial) ||
            !TryReadRail(second, start, end, direction, tolerance, out var secondRail, out var secondRadial) ||
            firstRail.Start == secondRail.Start || firstRail.End == secondRail.End)
            return false;
        var turn = Math.Atan2(direction.Dot(firstRadial.Cross(secondRadial)), firstRadial.Dot(secondRadial));
        geometry = new(new(start, end), firstRail, secondRail, direction, firstRadial, turn, length);
        return true;
    }

    private readonly record struct StraightRoundGeometry(LineSegment3d Centerline, LineSegment3d FirstRail,
        LineSegment3d SecondRail, Vector3d Direction, Vector3d FirstRadial, double Turn, double Length);

    private static double ValidateRoundOffsets(RollingBallSupport first, RollingBallSupport second, double tolerance)
    {
        ValidatePositiveRoundOffsets(first, second, tolerance);
        var radius = Math.Abs(first.SignedOffset);
        if (radius != Math.Abs(second.SignedOffset))
            throw new ArgumentException("Both signed offsets must have the same positive finite magnitude.");
        return radius;
    }

    private static void ValidatePositiveRoundOffsets(RollingBallSupport first, RollingBallSupport second, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(first.Surface);
        ArgumentNullException.ThrowIfNull(second.Surface);
        if (!(tolerance > 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (first.SignedOffset == 0 || second.SignedOffset == 0 ||
            !double.IsFinite(first.SignedOffset) || !double.IsFinite(second.SignedOffset))
            throw new ArgumentException("Both signed offsets must have positive finite magnitude.");
    }

    private static bool TryReadPlaneNormal(PlanarSurface3d plane, out Vector3d normal)
    {
        normal = default;
        return plane.AxisU.TryNormalizeDirection(out var u) && plane.AxisV.TryNormalizeDirection(out var v) &&
            u.Cross(v).TryNormalizeDirection(out normal);
    }

    private readonly record struct Support(Point3d Origin, Vector3d Direction, double Radius, double Offset)
    {
        public bool IsPlane => Radius == 0;

        public double Distance(Point3d point)
        {
            var offset = point.OffsetFrom(Origin);
            var axial = offset.Dot(Direction);
            return IsPlane ? axial : offset.Subtract(Direction.Scale(axial)).Length - Radius;
        }

        public Point3d AxisPointAt(Point3d point) => Origin.Along(Direction, point.OffsetFrom(Origin).Dot(Direction));
    }

    private static bool TryReadSupport(RollingBallSupport input, out Support support)
    {
        support = default;
        if (input.Surface is PlanarSurface3d plane && TryReadPlaneNormal(plane, out var normal))
        {
            support = new(plane.Origin, normal, 0, input.SignedOffset);
            return true;
        }
        if (input.Surface is not CylinderSurface3d cylinder ||
            !(cylinder.Radius + input.SignedOffset > 0 && double.IsFinite(cylinder.Radius + input.SignedOffset)))
            return false;
        support = new(cylinder.Frame.Origin, cylinder.Frame.ZAxis, cylinder.Radius, input.SignedOffset);
        return true;
    }

    private static bool TryReadSpine(Support first, Support second, Point3d hint, out Line3d spine)
    {
        spine = default;
        if (first.IsPlane && second.IsPlane)
        {
            var a = first.Direction;
            var b = second.Direction;
            var cross = a.Cross(b);
            var determinant = cross.LengthSquared;
            if (!(determinant > AngularRoundoff * AngularRoundoff) || !cross.TryNormalizeDirection(out var direction))
                return false;
            // Solve on a section through the hint to avoid a large world-coordinate origin in the system.
            var r1 = first.Origin.OffsetFrom(hint).Dot(a) + first.Offset;
            var r2 = second.Origin.OffsetFrom(hint).Dot(b) + second.Offset;
            var point = hint.Along(b.Cross(cross), r1 / determinant).Along(cross.Cross(a), r2 / determinant);
            if (!point.IsFinite)
                return false;
            spine = new(point, direction);
            return true;
        }

        var cylinder = first.IsPlane ? second : first;
        var other = first.IsPlane ? first : second;
        var center = cylinder.AxisPointAt(hint);
        if (!center.IsFinite)
            return false;
        var circle = OffsetCircle(cylinder, center);
        Span<Point3d> crossings = stackalloc Point3d[2];
        var count = 0;
        var found = other.IsPlane
            ? Math.Abs(other.Direction.Dot(cylinder.Direction)) <= AngularRoundoff &&
                circle.TryIntersectPlane(new(other.Origin.Along(other.Direction, other.Offset), other.Direction),
                    crossings, out count, out _)
            : other.Direction.Cross(cylinder.Direction).Length <= AngularRoundoff &&
                circle.TryIntersectProjectedCircle(OffsetCircle(other, other.Origin), crossings, out count, out _);
        if (!found || count != 2)
            return false;
        // The circle routines return the two crossings in the reverse order of the native spine's candidates.
        var nearest = crossings[0].OffsetFrom(hint).Length < crossings[1].OffsetFrom(hint).Length ? crossings[0] : crossings[1];
        spine = new(nearest, cylinder.Direction);
        return true;
    }

    private static Circle3d OffsetCircle(Support cylinder, Point3d center) =>
        new(Frame3d.FromPlane(cylinder.Direction, 0).Translate(center.OffsetFrom(default)), cylinder.Radius + cylinder.Offset);

    private static bool TryReadRail(Support support, Point3d start, Point3d end, Vector3d spineDirection, double tolerance,
        out LineSegment3d rail, out Vector3d radial)
    {
        rail = default;
        radial = default;
        if (!(Math.Abs(support.Distance(start) - support.Offset) <= tolerance &&
            Math.Abs(support.Distance(end) - support.Offset) <= tolerance))
            return false;
        var normal = support.Direction;
        if (!support.IsPlane && !start.OffsetFrom(support.AxisPointAt(start)).TryNormalizeDirection(out normal))
            return false;
        radial = normal.Scale(-Math.Sign(support.Offset));
        // The two feet keep the same radial direction over the entire straight spine.
        if (Math.Abs(radial.Dot(spineDirection)) > AngularRoundoff)
            return false;
        var a = start.Along(radial, Math.Abs(support.Offset));
        var b = end.Along(radial, Math.Abs(support.Offset));
        if (!a.IsFinite || !b.IsFinite || a == b)
            return false;
        rail = new(a, b);
        return true;
    }

    private static bool RailMatches(BSplineSurface surface, LineSegment3d rail, double across, double tolerance)
    {
        var (start, end) = surface.DomainU;
        return surface.Evaluate(start, across).OffsetFrom(rail.Start).Length <= tolerance &&
            surface.Evaluate(end, across).OffsetFrom(rail.End).Length <= tolerance;
    }
}
