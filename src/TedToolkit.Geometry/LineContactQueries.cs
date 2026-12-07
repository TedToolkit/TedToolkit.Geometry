// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore/src/query/line_meeting.rs.

namespace TedToolkit.Geometry;

/// <summary>Measures signed line meetings and distances across a surface.</summary>
public static class LineContactQueries
{
    /// <summary>Chooses the nearer of the two meetings on opposite sides of a line's origin.</summary>
    /// <param name="ahead">The nonnegative distance measured forward, or null for no meeting.</param>
    /// <param name="behind">The nonnegative distance measured backward, or null for no meeting.</param>
    /// <returns>The signed distance, with a tie going forward, or null when both sides miss.</returns>
    public static double? ChooseSignedDistance(double? ahead, double? behind) => (ahead, behind) switch
    {
        (double forward, double backward) => backward < forward ? -backward : forward,
        (_, double backward) => -backward,
        _ => ahead,
    };

    /// <summary>Measures a displacement along the direction in which a point leaves a surface.</summary>
    /// <param name="point">The reference position.</param>
    /// <param name="surfaceFoot">The closest position on the surface to the reference position.</param>
    /// <param name="target">The position whose displacement from the reference is measured.</param>
    /// <returns>The absolute projected distance, or Euclidean distance when the reference is within 1e-12 of its foot.</returns>
    public static double MeasureDistanceAcrossSurface(Point3d point, Point3d surfaceFoot, Point3d target)
    {
        var offset = target.OffsetFrom(point);
        var normal = point.OffsetFrom(surfaceFoot);
        return normal.TryGetLengthAndDirection(out var length, out var direction) && length * length > 1e-24
            ? Math.Abs(offset.Dot(direction)) : offset.Length;
    }
}
