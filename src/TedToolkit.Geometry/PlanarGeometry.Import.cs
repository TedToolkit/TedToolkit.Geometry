// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's prism/import_geometry.rs.

namespace TedToolkit.Geometry;

/// <summary>The representability of an imported planar ellipse's supporting data.</summary>
public enum EllipseSupportStatus
{
    /// <summary>Both axes and the center can be represented.</summary>
    Valid,
    /// <summary>The center, major axis, or axis ratio is invalid.</summary>
    InvalidMajorAxis,
    /// <summary>The minor axis collapses at the represented precision.</summary>
    CollapsedMinorAxis,
}

public static partial class PlanarGeometry
{
    /// <summary>Multiplies each coordinate by the supplied unit scale.</summary>
    /// <remarks>Each component uses ordinary double multiplication, including its overflow and underflow behavior.</remarks>
    public static Point2d ScaleCoordinates(Point2d point, double scale) => new(point.X * scale, point.Y * scale);

    /// <summary>Tests whether any nonzero source coordinate rounded to zero during unit conversion.</summary>
    public static bool HasCollapsedCoordinate(Point2d source, Point2d scaled) =>
        (source.X != 0 && scaled.X == 0) || (source.Y != 0 && scaled.Y == 0);

    /// <summary>Expresses a point in units of a horizontal chord, measured from the leading X coordinate.</summary>
    /// <param name="point">The source point.</param>
    /// <param name="leadingX">The left endpoint's X coordinate.</param>
    /// <param name="trailingX">The right endpoint's X coordinate.</param>
    /// <param name="coordinates">The coordinates in chord units on success.</param>
    /// <returns>True for finite values, a finite positive chord, and a finite result.</returns>
    public static bool TryGetChordCoordinates(Point2d point, double leadingX, double trailingX, out Point2d coordinates)
    {
        coordinates = default;
        var chord = trailingX - leadingX;
        if (!IsFinite(point) || !(chord > 0 && double.IsFinite(chord)))
            return false;
        var normalized = new Point2d((point.X - leadingX) / chord, point.Y / chord);
        if (!IsFinite(normalized))
            return false;
        coordinates = normalized;
        return true;
    }

    /// <summary>Checks whether the supplied center, major-axis vector, and minor-to-major ratio represent an ellipse.</summary>
    /// <param name="center">The ellipse center.</param>
    /// <param name="majorAxis">The vector from the center to a major-axis endpoint.</param>
    /// <param name="ratio">The finite positive radius ratio, at most one.</param>
    /// <returns>The status of the original support, including a separately diagnosed collapsed minor axis.</returns>
    public static EllipseSupportStatus ClassifyEllipseSupport(Point2d center, Vector2d majorAxis, double ratio)
    {
        var radius = double.Hypot(majorAxis.X, majorAxis.Y);
        if (!IsFinite(center) || !(radius > 0 && double.IsFinite(radius)) || !(ratio > 0 && ratio <= 1))
            return EllipseSupportStatus.InvalidMajorAxis;
        var minorAxis = new Vector2d(-majorAxis.Y * ratio, majorAxis.X * ratio);
        return minorAxis == default || radius * ratio == 0
            ? EllipseSupportStatus.CollapsedMinorAxis : EllipseSupportStatus.Valid;
    }

    /// <summary>Scales a point and adds the displacement using one rounded multiply-add per coordinate.</summary>
    public static Point2d TransformSourceAnchor(Point2d point, double scale, Vector2d translation) =>
        new(Math.FusedMultiplyAdd(point.X, scale, translation.X), Math.FusedMultiplyAdd(point.Y, scale, translation.Y));

    private static bool IsFinite(Point2d point) => double.IsFinite(point.X) && double.IsFinite(point.Y);
}
