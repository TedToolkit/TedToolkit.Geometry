// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the curved edge and corner sections in offset/offset_executive/reach.rs.

using Section = TedToolkit.Geometry.OffsetSectionGeometry;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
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
