// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the flat-hole identity and planar chart queries in SolidCore. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class SheetLayout
{
    /// <summary>Tests whether two flat circles identify the same perforation within a strict tolerance.</summary>
    /// <param name="first">The perforation already defined in the chart.</param>
    /// <param name="second">The perforation to compare in the same chart.</param>
    /// <param name="tolerance">The distance permitted for both center and radius differences.</param>
    /// <returns>True when the center distance and absolute radius difference are both less than the tolerance.</returns>
    public static bool AreSamePerforation(ProfileCircle first, ProfileCircle second, double tolerance) =>
        first.Center.DistanceTo(second.Center) < tolerance && Math.Abs(first.Radius - second.Radius) < tolerance;

    /// <summary>Maps a segment drawn on a planar sheet face into the planar panel chart.</summary>
    /// <param name="panelFrame">The panel surface frame with its Z axis directed into the sheet.</param>
    /// <param name="thickness">The depth of the far sheet face.</param>
    /// <param name="planeOrigin">A point on the drawing plane.</param>
    /// <param name="planeNormal">The drawing plane's unit normal in world coordinates.</param>
    /// <param name="segment">The segment drawn in the plane.</param>
    /// <param name="projected">The segment endpoints in the planar chart on success.</param>
    /// <param name="farSide">True if the drawing plane agrees with the face a thickness into the panel.</param>
    /// <returns>True when the drawing plane lies within the angular and position tolerances of a panel face.</returns>
    public static bool TryGetLineInPanelChart(Frame3d panelFrame, double thickness, Point3d planeOrigin, Vector3d planeNormal,
        LineSegment3d segment, [NotNullWhen(true)] out ProfileLine? projected, out bool farSide)
    {
        const double alignmentTolerance = 1e-6;
        projected = null;
        farSide = false;
        if (panelFrame.ZAxis.Cross(planeNormal).Length > alignmentTolerance)
            return false;
        var depth = panelFrame.ToLocal(planeOrigin).Z;
        farSide = Math.Abs(depth - thickness) < alignmentTolerance;
        if (!farSide && !(Math.Abs(depth) < alignmentTolerance))
            return false;
        var first = panelFrame.ToLocal(segment.Start);
        var second = panelFrame.ToLocal(segment.End);
        projected = new(new(first.X, first.Y), new(second.X, second.Y));
        return true;
    }
}
