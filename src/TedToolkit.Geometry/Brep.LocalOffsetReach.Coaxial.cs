// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curved edge and corner sections in offset/offset_executive/reach.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Section = TedToolkit.Geometry.OffsetSectionGeometry;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    // reach.rs::coaxial_circle, coaxial_shift and coaxial_plane_meeting. Use the bounded
    // edge spline itself, including every span of an authored partial or reversed rim.
    internal readonly record struct CoaxialRim(Section.AxialSupport Wall, Interval Radius, Interval Height)
    {
        internal static CoaxialRim? Read(BSplineCurve curve, Section.AxialSupport? support, double tolerance,
            CancellationToken cancellationToken)
        {
            if (support is not { } wall || curve.Degree != 2 || curve.Weights.IsEmpty)
                return null;

            // A candidate radius only selects the cylinder equation. The homogeneous
            // residual proof bounds radial drift throughout each rational span.
            var (start, height) = wall.Coordinates(curve.Evaluate(curve.DomainStart));
            var radius = start.Low + (start.High - start.Low) / 2;
            if (!(radius > 0 && double.IsFinite(radius) && height.IsFinite))
                return null;
            var cylinder = new CylinderSurface3d(wall.Frame, radius);
            if (!curve.TryBoundAnalyticSupportGap(cylinder, out var gap, cancellationToken: cancellationToken))
                return null;

            // For the transverse plane equation positive weights give a convex hull
            // of the control heights, measured along the normalized wall axis.
            var hull = height;
            foreach (var point in curve.ControlPoints)
                hull = hull.Hull(wall.Coordinates(point).Height);
            var rounding = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(512) * (1 + height.Magnitude + radius));
            var radial = Interval.Outward(radius - gap, radius + gap);
            if (!(gap <= rounding && (hull - height).Magnitude <= rounding && radial.Low > 0 && radial.IsFinite))
                return null;
            return new CoaxialRim(wall, radial, hull);
        }

        internal double? Shift(double tolerance)
        {
            Interval slope = Wall.Slope;
            var radius = Wall.Radius + slope * Height;
            var squared = slope.Square();
            var foot = (radius + squared * Radius) / (1 + squared);
            if (!(foot.Low > tolerance))
                return null;
            var shift = (Radius - radius) / new RoundedVector3d(1, slope, 0).ScaledLength();
            return shift.IsFinite ? shift.Magnitude : null;
        }

        internal Section.Meeting? Meet(Plane3d? plane)
        {
            if (plane is not { } cap || cap.Normal.Cross(Wall.Frame.ZAxis) != default)
                return null;
            var station = Wall.Coordinates(cap.Origin).Height;
            var radius = Wall.Radius + (Interval)Wall.Slope * station;
            if (!(radius.Low > 0 && radius.IsFinite && station.IsFinite))
                return null;
            var reach = new RoundedVector3d(station - Height, radius - Radius, 0).ScaledLength();
            return reach.IsFinite ? new Section.Meeting(reach.High, Crossing: true) : null;
        }
    }

    private static double BoundConicalShift(BSplineCurve curve, Section.AxialSupport wall, double tolerance)
    {
        if (curve.TryGetAnalyticGeometry(out var geometry) && geometry is LineSegment3d line)
        {
            RequireMeridianGenerator(line, wall.Frame, tolerance);
            return AddCylindricalRoundoff(curve, Math.Max(wall.Distance(line.Start, tolerance), wall.Distance(line.End, tolerance)));
        }
        ReadCylindricalSection(curve, wall.Frame, out var at, out _, out var circular);
        if (!circular)
            throw new NotSupportedException("The cone shift requires a meridian generator or a coaxial circle.");
        return AddCylindricalRoundoff(curve, wall.Distance(at, tolerance));
    }

    private static Section.Meeting LocalConicEdgeMeeting(BSplineCurve curve, LocalReachSupport a, LocalReachSupport b, double tolerance)
    {
        if (b.Sphere is not null || b.Plane.HasValue)
            (a, b) = (b, a);
        if (a.Sphere is { } sphere && b.Radial is { } wall)
        {
            ReadCylindricalSection(curve, wall.Frame, out var at, out _, out var circular);
            if (!circular)
                throw new NotSupportedException("A coaxial spherical meeting requires a circular rim.");
            var meeting = Section.MeetCoaxialSphere(at, wall, sphere, tolerance);
            return meeting with { Reach = AddCylindricalRoundoff(curve, meeting.Reach) };
        }
        if (a.Plane is { } plane && b.Cone is not null && b.Radial is { } cone &&
            curve.TryGetAnalyticGeometry(out var geometry) && geometry is LineSegment3d line)
        {
            RequireMeridianGenerator(line, cone.Frame, tolerance);
            RequireAxialPlane(plane, cone.Frame, line.Start, tolerance);
            RequireAxialPlane(plane, cone.Frame, line.End, tolerance);
            // Along a meridian generator, its signed perpendicular distance to the replacement
            // line is affine. Positive radii at both feet keep the whole span on the same nappe.
            var reach = Math.Max(cone.Distance(line.Start, tolerance), cone.Distance(line.End, tolerance));
            return new(AddCylindricalRoundoff(curve, reach), Crossing: true);
        }
        throw new NotSupportedException("This pair does not define a supported coaxial rim or axial generator.");
    }

    private static double LocalConicCornerMeeting(Point3d at, LocalReachSupport a, LocalReachSupport b, LocalReachSupport c, double tolerance)
    {
        if (a.Plane is not { } plane)
            throw new NotSupportedException("The spherical corner requires one axial plane.");
        if (c.Sphere is not null)
            (b, c) = (c, b);
        if (b.Sphere is not { } sphere || c.Radial is not { } wall)
            throw new NotSupportedException("The spherical corner requires one spherical and one coaxial conical or cylindrical support.");
        RequireAxialPlane(plane, wall.Frame, at, tolerance);
        return Section.MeetCoaxialSphere(at, wall, sphere, tolerance).Reach;
    }

    private static void RequireMeridianGenerator(LineSegment3d line, Frame3d frame, double tolerance)
    {
        var first = frame.ToLocal(line.Start);
        var last = frame.ToLocal(line.End);
        var r0 = double.Hypot(first.X, first.Y);
        var r1 = double.Hypot(last.X, last.Y);
        if (!(r0 > tolerance && r1 > tolerance) ||
            Math.Abs(first.X / r0 * (last.Y / r1) - first.Y / r0 * (last.X / r1)) > CertifiedGeometry.Gamma(256) ||
            first.X / r0 * (last.X / r1) + first.Y / r0 * (last.Y / r1) <= 0)
            throw new NotSupportedException("The line does not remain in one radial half-plane.");
    }

    private static void RequireAxialPlane(Plane3d plane, Frame3d frame, Point3d at, double tolerance)
    {
        var scale = Math.Max(1, Math.Max(at.MaximumMagnitude, Math.Max(plane.Origin.MaximumMagnitude, frame.Origin.MaximumMagnitude)));
        var roundoff = Math.Min(tolerance / 16, CertifiedGeometry.Gamma(256) * scale);
        if (!(Math.Abs(plane.Normal.Dot(frame.ZAxis)) <= CertifiedGeometry.Gamma(256) &&
            Section.PlaneDistance(frame.Origin, new(plane)) <= roundoff && Section.PlaneDistance(at, new(plane)) <= roundoff))
            throw new NotSupportedException("The plane does not contain the axis and the original meridian witness.");
    }
}
