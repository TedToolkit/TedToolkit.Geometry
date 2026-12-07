// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's math.rs::{picture_frame,picture_fit,lifted_quad,parallelogram_point}.

namespace TedToolkit.Geometry;

/// <summary>Represents four ordered corners in space.</summary>
/// <param name="BottomLeft">The reference corner.</param>
/// <param name="BottomRight">The corner along the bottom edge.</param>
/// <param name="TopRight">The opposite corner.</param>
/// <param name="TopLeft">The corner along the left edge.</param>
public readonly record struct Quadrilateral3d(Point3d BottomLeft, Point3d BottomRight, Point3d TopRight, Point3d TopLeft)
{
    /// <summary>Creates a parallelogram from the bottom edge and either a left edge or a signed aspect.</summary>
    /// <param name="bottomLeft">The first corner of the bottom edge.</param>
    /// <param name="bottomRight">The second corner of the bottom edge.</param>
    /// <param name="topLeft">The optional specified end of the left edge.</param>
    /// <param name="normal">A unit plane normal used to choose the left edge when <paramref name="topLeft"/> is absent.</param>
    /// <param name="heightToWidth">The signed length ratio used when <paramref name="topLeft"/> is absent.</param>
    /// <param name="quad">The parallelogram on success, in bottom-left, bottom-right, top-right, top-left order.</param>
    /// <returns>True when the edges are finite, longer than 1e-9, and the sine of their included angle exceeds 1e-6.</returns>
    public static bool TryCreateParallelogram(Point3d bottomLeft, Point3d bottomRight, Point3d? topLeft,
        Vector3d normal, double heightToWidth, out Quadrilateral3d quad)
    {
        quad = default;
        var along = bottomRight.OffsetFrom(bottomLeft);
        var up = topLeft is { } corner ? corner.OffsetFrom(bottomLeft) : normal.Cross(along).Scale(heightToWidth);
        if (!HasArea(along, up))
            return false;
        var right = bottomRight.Along(up, 1);
        var left = bottomLeft.Along(up, 1);
        if (!(right.IsFinite && left.IsFinite))
            return false;
        quad = new(bottomLeft, bottomRight, right, left);
        return true;
    }

    /// <summary>Compares the frame's left edge with the perpendicular edge for a requested aspect.</summary>
    /// <param name="heightToWidth">The requested height divided by the bottom edge length.</param>
    /// <param name="fit">The bottom edge length and whether the requested perpendicular corner is displaced past the fit tolerance.</param>
    /// <returns>True when the bottom and left edges define a usable frame.</returns>
    public bool TryGetAspectFit(double heightToWidth, out (double Width, bool IsStretched) fit)
    {
        fit = default;
        var along = BottomRight.OffsetFrom(BottomLeft);
        var up = TopLeft.OffsetFrom(BottomLeft);
        if (!along.Cross(up).TryUnitize(out var unit) || !HasArea(along, up) || !double.IsFinite(heightToWidth))
            return false;
        var width = Math.Sqrt(along.LengthSquared);
        var height = width * heightToWidth;
        var nominal = BottomLeft.Along(unit.Cross(along), heightToWidth);
        if (!double.IsFinite(height) || !nominal.IsFinite)
            return false;
        var displacement = Math.Sqrt(TopLeft.OffsetFrom(nominal).LengthSquared);
        fit = (width, displacement > 1e-6 * (1 + Math.Max(width, height)));
        return true;
    }

    /// <summary>Returns copies offset by equal signed distances on either side of the bottom and left edges' plane.</summary>
    /// <param name="distance">The signed offset in model units.</param>
    /// <param name="offsets">The unit normal and the two copies on success.</param>
    /// <returns>True when the normal and all displaced corner coordinates are representable.</returns>
    public bool TryOffsetBothSides(double distance, out (Vector3d Normal, Quadrilateral3d Front, Quadrilateral3d Back) offsets)
    {
        offsets = default;
        if (!(IsFinite && double.IsFinite(distance)) ||
            !BottomRight.OffsetFrom(BottomLeft).Cross(TopLeft.OffsetFrom(BottomLeft)).TryUnitize(out var normal))
            return false;
        var front = Offset(normal, distance);
        var back = Offset(normal, -distance);
        if (!front.IsFinite || !back.IsFinite)
            return false;
        offsets = (normal, front, back);
        return true;
    }

    /// <summary>Evaluates the parallelogram defined by the bottom and left edges.</summary>
    /// <param name="u">The signed fraction along the bottom edge.</param>
    /// <param name="v">The signed fraction along the left edge.</param>
    /// <returns>The reference corner plus the two scaled edge vectors.</returns>
    public Point3d EvaluateParallelogram(double u, double v) =>
        BottomLeft.Along(BottomRight.OffsetFrom(BottomLeft), u).Along(TopLeft.OffsetFrom(BottomLeft), v);

    private bool IsFinite => BottomLeft.IsFinite && BottomRight.IsFinite && TopRight.IsFinite && TopLeft.IsFinite;

    private Quadrilateral3d Offset(Vector3d direction, double distance) =>
        new(BottomLeft.Along(direction, distance), BottomRight.Along(direction, distance),
            TopRight.Along(direction, distance), TopLeft.Along(direction, distance));

    private static bool HasArea(Vector3d along, Vector3d up)
    {
        var width = Math.Sqrt(along.LengthSquared);
        var height = Math.Sqrt(up.LengthSquared);
        return width > 1e-9 && height > 1e-9 && double.IsFinite(width) && double.IsFinite(height) &&
            Math.Sqrt(along.Cross(up).LengthSquared) > 1e-6 * width * height;
    }
}
