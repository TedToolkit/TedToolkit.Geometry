// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the across-profile WallCloses result from solidcore/src/primitive/primitive_creation/p2/taper.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

public static partial class BrepPrimitives
{
    private static bool TryFindDraftWallMeeting(BSplineCurve[] profile, Vector3d normal, double height, double offset,
        double tolerance, out Point3d contact)
    {
        contact = default;
        if (profile.Length != 6 || !IsCoordinateDirection(normal) || !(height > 0 && offset > tolerance))
            return false;

        var curvedIndex = Array.FindIndex(profile, curve =>
            curve is { Degree: 2, IsClamped: true } && curve.ControlPoints.Length == 3 && curve.Weights.IsEmpty);
        if (curvedIndex < 0)
            return false;

        // The quadratic rises from the notch. In traversal order it is followed by the top,
        // opposite side, bottom, upright and straight notch wall.
        var profileCurve = profile[curvedIndex];
        for (var i = 1; i < profile.Length; i++)
        {
            var wall = profile[(curvedIndex + i) % profile.Length];
            var previous = profile[(curvedIndex + i - 1) % profile.Length];
            if (wall.Degree != 1 || wall.ControlPoints.Length != 2 || !wall.Weights.IsEmpty ||
                wall.ControlPoints[0] != previous.ControlPoints[^1])
                return false;
        }

        var topLeft = profile[(curvedIndex + 1) % profile.Length].ControlPoints[^1];
        var origin = profile[(curvedIndex + 2) % profile.Length].ControlPoints[^1];
        var bottomRight = profile[(curvedIndex + 3) % profile.Length].ControlPoints[^1];
        var uprightTop = profile[(curvedIndex + 4) % profile.Length].ControlPoints[^1];
        var notch = profileCurve.ControlPoints[0];
        var middle = profileCurve.ControlPoints[1];
        var topRight = profileCurve.ControlPoints[^1];
        if (profile[(curvedIndex + 5) % profile.Length].ControlPoints[^1] != notch)
            return false;

        var bottom = bottomRight.OffsetFrom(origin);
        var xAxis = new Vector3d(Math.Sign(bottom.X), Math.Sign(bottom.Y), Math.Sign(bottom.Z));
        var yAxis = normal.Cross(xAxis);
        if (!IsCoordinateDirection(xAxis) || !IsCoordinateDirection(yAxis))
            return false;
        var originZ = normal.Dot(origin.OffsetFrom(default));
        if (!OnPlane(topLeft) || !OnPlane(bottomRight) || !OnPlane(uprightTop) || !OnPlane(notch) ||
            !OnPlane(middle) || !OnPlane(topRight) || Project(topLeft, xAxis) != Project(origin, xAxis) ||
            Project(uprightTop, xAxis) != Project(bottomRight, xAxis) ||
            Project(topLeft, yAxis) != Project(topRight, yAxis))
            return false;

        var width = X(bottomRight);
        var top = Y(topLeft);
        var upright = Y(uprightTop);
        var notchX = X(notch);
        var notchY = Y(notch);
        var dx1 = X(middle) - notchX;
        var dy1 = Y(middle) - notchY;
        var dx2 = X(topRight) - X(middle);
        var dy2 = top - Y(middle);
        var room = 4 * tolerance;
        if (!(dx1.Low > room && dy1.Low > room && dx2.Low > room && dy2.Low > room &&
            (upright - notchY).Low > room && (width - X(topRight) - offset).Low > room &&
            (notchX - 2 * offset).Low > room && (top - notchY - 2 * offset).Low > room &&
            (top - upright - offset).Low > room))
            return false;

        // Positive coordinate derivatives and a regular left offset make the whole curved
        // run increasing in x and y. Its x range misses the two side walls, and its y range
        // crosses the top once. |B' x B''| is constant for a quadratic Bezier.
        var speed = (Interval)(2 * Math.Min(dx1.Low, dx2.Low));
        var curvature = ((dx1 * dy2 - dy1 * dx2) * 4) / (speed * speed * speed);
        if (!(curvature.IsFinite && (offset * (Interval)curvature.Magnitude).High < 1))
            return false;

        var incoming = (upright - notchY) / (width - notchX);
        var outgoing = dy1 / dx1;
        var opening = outgoing - incoming;
        if (!(opening.Low > 0))
            return false;

        // For inset d, the two translated notch tangents meet at x = notchX - travel*d.
        // The opposite wall is x = d. The tangent extension turns toward that wall, while
        // all other sections stay in their respective strips until this unique crossing.
        var incomingNormal = NormalLength(incoming);
        var outgoingNormal = NormalLength(outgoing);
        var travel = (incomingNormal + outgoingNormal) / opening;
        var fall = incoming * travel + incomingNormal;
        if (!((travel - outgoing / outgoingNormal).Low > 0 &&
            (notchY - fall * offset - offset).Low > room))
            return false;

        var insetAtContact = notchX / (1 + travel);
        var yAtContact = notchY - fall * insetAtContact;
        var zAtContact = (Interval)height * insetAtContact / offset;
        var uncertainty = CertifiedGeometry.Gamma(16) * (origin.MaximumMagnitude + width.Magnitude + top.Magnitude + height);
        if (!(insetAtContact.Low > room && insetAtContact.High < offset - room &&
            zAtContact.Low > room && zAtContact.High < height - room &&
            insetAtContact.High - insetAtContact.Low <= tolerance / 16 &&
            yAtContact.High - yAtContact.Low <= tolerance / 16 &&
            zAtContact.High - zAtContact.Low <= tolerance / 16 && uncertainty <= tolerance / 16))
            return false;

        contact = origin.Along(xAxis, new ParameterInterval(insetAtContact.Low, insetAtContact.High).Midpoint)
            .Along(yAxis, new ParameterInterval(yAtContact.Low, yAtContact.High).Midpoint)
            .Along(normal, new ParameterInterval(zAtContact.Low, zAtContact.High).Midpoint);
        return contact.IsFinite;

        bool OnPlane(Point3d p) => Project(p, normal) == originZ;
        Interval X(Point3d p) => ((Interval)Project(p, xAxis)).TightSubtract(Project(origin, xAxis));
        Interval Y(Point3d p) => ((Interval)Project(p, yAxis)).TightSubtract(Project(origin, yAxis));

        static bool IsCoordinateDirection(Vector3d direction) => direction.MaximumMagnitude == 1 &&
            ((direction.X == 0 && direction.Y == 0) || (direction.X == 0 && direction.Z == 0) ||
             (direction.Y == 0 && direction.Z == 0));
        static double Project(Point3d p, Vector3d direction) => direction.Dot(p.OffsetFrom(default));

        static Interval NormalLength(Interval slope)
        {
            var square = 1 + slope.Square();
            return Interval.Outward(Math.Sqrt(square.Low), Math.Sqrt(square.High));
        }
    }
}
