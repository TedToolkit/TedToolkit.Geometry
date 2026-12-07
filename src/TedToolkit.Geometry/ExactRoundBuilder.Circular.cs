// Adapts coaxial meridians and circle_spine_station in SolidCore's blend/fillet_exact.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A circular-spine round with its exact toroidal patch and contact curves.</summary>
public sealed class CircularRoundPatch
{
    internal CircularRoundPatch(BSplineSurface surface, CircularArc3d section, CircularArc3d firstRail,
        CircularArc3d secondRail, CircularArc3d centerline)
    {
        Surface = surface;
        Section = section;
        FirstRail = firstRail;
        SecondRail = secondRail;
        Centerline = centerline;
    }

    /// <summary>Gets the rational patch on a unit UV square. U follows the spine and V crosses from the first rail to the second.</summary>
    public BSplineSurface Surface { get; }

    /// <summary>Gets the section across the two rails at the start of the sweep.</summary>
    public CircularArc3d Section { get; }

    /// <summary>Gets the circular contact curve on the first support.</summary>
    public CircularArc3d FirstRail { get; }

    /// <summary>Gets the circular contact curve on the second support.</summary>
    public CircularArc3d SecondRail { get; }

    /// <summary>Gets the circular arc traveled by the ball's center in increasing U order.</summary>
    public CircularArc3d Centerline { get; }

    /// <summary>Creates an open B-rep sheet. A full turn shares one meridian seam between its two UV sides.</summary>
    public Brep ToBrep() => Centerline.EndAngleRadians == Math.Tau
        ? BrepPrimitives.CreateCircularRoundSheet(Surface, SurfaceLabel)
        : BrepPrimitives.CreateRectangularSplineSheet(Surface, SurfaceLabel);

    internal TorusFaceLabel SurfaceLabel
    {
        get
        {
            var frame = Centerline.Circle.Frame;
            var firstRadius = Section.Circle.Frame.XAxis;
            var phase = Math.Atan2(firstRadius.Dot(frame.ZAxis), firstRadius.Dot(frame.XAxis));
            return new(frame, Centerline.Circle.Radius, Section.Circle.Radius, phase);
        }
    }
}

public static partial class ExactRoundBuilder
{
    /// <summary>Builds a constant-radius round whose offset supports intersect along a circle.</summary>
    /// <param name="first">An oriented plane, cylinder, cone, sphere, or ring torus and its signed ball offset.</param>
    /// <param name="second">The other support with a signed offset of the same magnitude.</param>
    /// <param name="startHint">Chooses the intersecting meridian nearest the point and fixes the sweep's starting radial direction.</param>
    /// <param name="sweepRadians">A nonzero signed turn of at most 2π. Positive turns follow the selected axis.</param>
    /// <param name="patch">The exact patch and contact arcs on success.</param>
    /// <param name="tolerance">The finite positive distance tolerance for common axes and contacts.</param>
    /// <remarks>
    /// The first cylindrical, conical or toroidal support supplies the axis direction. For two spheres
    /// it points from the first center to the second. For a plane and sphere it follows the plane normal.
    /// </remarks>
    /// <returns>False when the offsets have no regular circular spine or the section touches the axis.</returns>
    /// <exception cref="ArgumentNullException">A support surface is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or sweep is invalid.</exception>
    /// <exception cref="ArgumentException">The hint is nonfinite or the offsets do not describe one positive finite radius.</exception>
    public static bool TryCreateCircularRound(RollingBallSupport first, RollingBallSupport second, Point3d startHint, double sweepRadians,
        [NotNullWhen(true)] out CircularRoundPatch? patch, double tolerance = 1e-8)
    {
        var ballRadius = ValidateRoundOffsets(first, second, tolerance);
        var width = Math.Abs(sweepRadians);
        if (!(width > 0 && width <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(sweepRadians));
        if (!startHint.IsFinite)
            throw new ArgumentException("The centerline hint must be finite.", nameof(startHint));

        patch = null;
        // Choose the same unsigned axis for both the branch search and the contacts.
        if (!TryReadRevolvedSupport(first.Surface, out var a) || !TryReadRevolvedSupport(second.Surface, out var b) ||
            !TryReadCommonAxis(a, b, tolerance, out var axis))
            return false;
        var hint = startHint.OffsetFrom(axis.Origin);
        var z = hint.Dot(axis.Direction);
        var radial = hint.Subtract(axis.Direction.Scale(z));
        if (!radial.TryNormalizeDirection(out var outward))
            return false;

        var firstMeridian = a.MeridianAbout(axis);
        var secondMeridian = b.MeridianAbout(axis);
        if (!firstMeridian.TryOffset(first.SignedOffset, tolerance, out var firstOffset) ||
            !secondMeridian.TryOffset(second.SignedOffset, tolerance, out var secondOffset) ||
            !TryReadCircularStation(firstOffset, secondOffset, new(radial.Length, z, 0), tolerance, out var station) ||
            !firstMeridian.TryFoot(station, first.SignedOffset, tolerance, out var firstFoot) ||
            !secondMeridian.TryFoot(station, second.SignedOffset, tolerance, out var secondFoot))
            return false;

        var origin = axis.Origin.Along(axis.Direction, station.Y);
        if (!Frame3d.TryCreateFromStep(origin, axis.Direction.Scale(Math.Sign(sweepRadians)), outward, out var frame))
            return false;
        var center = origin.Along(outward, station.X);
        Vector3d World(Vector3d meridian) => outward.Scale(meridian.X).Add(axis.Direction.Scale(meridian.Y));
        if (!firstFoot.OffsetFrom(station).TryNormalizeDirection(out var radiusA) ||
            !secondFoot.OffsetFrom(station).TryNormalizeDirection(out var radiusB))
            return false;
        var radiusWorld = World(radiusA);
        var sectionAxis = radiusWorld.Cross(World(radiusB));
        var angle = radiusA.AngleTo(radiusB);
        if (!(angle > MinimumSectionAngle && angle < Math.PI - MinimumSectionAngle) ||
            !Frame3d.TryCreateFromStep(center, sectionAxis, radiusWorld, out var sectionFrame) ||
            !SectionClearsAxis(sectionFrame, outward, station.X, ballRadius, angle, tolerance))
            return false;

        try
        {
            var section = new CircularArc3d(new(sectionFrame, ballRadius), 0, angle);
            var degrees = width == Math.Tau ? 360 : width * (180 / Math.PI);
            var form = BSplineSurface.CreateRevolutionSector(section.ToBSplineCurve(), frame, new(0, degrees));
            var firstRail = Orbit(firstFoot);
            var secondRail = Orbit(secondFoot);
            if (!form.LiesOnAnalyticSupport(new ToroidalSurface3d(frame, station.X, ballRadius)) ||
                !CircularRailMatches(form, firstRail, 0, tolerance) || !CircularRailMatches(form, secondRail, 1, tolerance))
                return false;
            patch = new(form, section, firstRail, secondRail, new(new(frame, station.X), 0, width));
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }

        CircularArc3d Orbit(Point3d foot) =>
            new(new(frame.Translate(axis.Direction.Scale(foot.Y - station.Y)), foot.X), 0, width);
    }

    private static bool CircularRailMatches(BSplineSurface surface, CircularArc3d rail, double v, double tolerance) =>
        surface.Evaluate(0, v).OffsetFrom(rail.Circle.Evaluate(0)).Length <= tolerance &&
        surface.Evaluate(1, v).OffsetFrom(rail.Circle.Evaluate(rail.EndAngleRadians)).Length <= tolerance;

    private static bool SectionClearsAxis(Frame3d section, Vector3d radial, double major, double radius, double angle, double tolerance)
    {
        var x = section.XAxis.Dot(radial);
        var y = section.YAxis.Dot(radial);
        var min = Math.Min(x, x * Math.Cos(angle) + y * Math.Sin(angle));
        var atMinimum = Math.Atan2(-y, -x);
        if (atMinimum >= 0 && atMinimum <= angle)
            min = -double.Hypot(x, y);
        return Math.FusedMultiplyAdd(radius, min, major) > tolerance;
    }
}
