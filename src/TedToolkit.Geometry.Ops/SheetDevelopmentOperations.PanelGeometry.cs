// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable planar chart query. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Tests whether two portable circles identify the same perforation within a strict tolerance.</summary>
    /// <param name="first">The perforation already defined in the chart.</param>
    /// <param name="second">The perforation to compare in the same chart.</param>
    /// <param name="tolerance">The distance permitted for both center and radius differences.</param>
    /// <returns>True when the center distance and absolute radius difference are both less than the tolerance.</returns>
    public static bool AreSamePerforation(SheetHoleRecord first, SheetHoleRecord second, double tolerance) =>
        SheetLayout.AreSamePerforation(new(ReadFlatPoint(first.Center), first.Radius),
            new(ReadFlatPoint(second.Center), second.Radius), tolerance);

    /// <summary>Maps the endpoints of a segment drawn on a sheet face into a placed panel's chart.</summary>
    /// <param name="fold">The spatial fold containing the panel frame.</param>
    /// <param name="panel">The index of the planar panel.</param>
    /// <param name="thickness">The depth of the far sheet face.</param>
    /// <param name="planeOrigin">A point on the drawing plane in world coordinates.</param>
    /// <param name="planeNormal">The drawing plane's unit normal.</param>
    /// <param name="start">The spatial start of the segment.</param>
    /// <param name="end">The spatial end of the segment.</param>
    /// <param name="projected">The portable segment in panel coordinates on success.</param>
    /// <param name="farSide">True if the drawing plane agrees with the face a thickness into the panel.</param>
    /// <returns>True when the chart is available and the drawing plane agrees with one of its faces.</returns>
    public static bool TryGetLineInPanelChart(SheetFold fold, int panel, double thickness, Coordinate3 planeOrigin,
        Coordinate3 planeNormal, Coordinate3 start, Coordinate3 end,
        [NotNullWhen(true)] out ProfileLineRecord? projected, out bool farSide)
    {
        projected = null;
        farSide = false;
        if ((uint)panel >= fold.PanelFrames.Length ||
            !SheetLayout.TryGetLineInPanelChart(fold.PanelFrames[panel], thickness, ToPoint(planeOrigin),
                new(planeNormal.X, planeNormal.Y, planeNormal.Z), new(ToPoint(start), ToPoint(end)), out var line, out farSide))
            return false;
        projected = new(WriteFlatPoint(line.Start), WriteFlatPoint(line.End));
        return true;

        static Point3d ToPoint(Coordinate3 point) => new(point.X, point.Y, point.Z);
    }
}
