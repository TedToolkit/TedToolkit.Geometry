// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/import_geometry.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Numeric operations on source coordinates from a planar geometry record.</summary>
public static class PlanarImportOperations
{
    /// <inheritdoc cref="PlanarGeometry.ScaleCoordinates"/>
    public static Coordinate2 ScaleCoordinates(Coordinate2 point, double scale) =>
        ToRecord(PlanarGeometry.ScaleCoordinates(ToPoint(point), scale));

    /// <inheritdoc cref="PlanarGeometry.HasCollapsedCoordinate"/>
    public static bool HasCollapsedCoordinate(Coordinate2 source, Coordinate2 scaled) =>
        PlanarGeometry.HasCollapsedCoordinate(ToPoint(source), ToPoint(scaled));

    /// <inheritdoc cref="PlanarGeometry.TryGetChordCoordinates"/>
    public static bool TryGetChordCoordinates(Coordinate2 point, double leadingX, double trailingX, out Coordinate2 coordinates)
    {
        var success = PlanarGeometry.TryGetChordCoordinates(ToPoint(point), leadingX, trailingX, out var normalized);
        coordinates = ToRecord(normalized);
        return success;
    }

    /// <inheritdoc cref="PlanarGeometry.ClassifyEllipseSupport"/>
    public static EllipseSupportStatus ClassifyEllipseSupport(Coordinate2 center, Coordinate2 majorAxis, double ratio) =>
        PlanarGeometry.ClassifyEllipseSupport(ToPoint(center), new(majorAxis.X, majorAxis.Y), ratio);

    /// <inheritdoc cref="PlanarGeometry.TransformSourceAnchor"/>
    public static Coordinate2 TransformSourceAnchor(Coordinate2 point, double scale, Coordinate2 translation) =>
        ToRecord(PlanarGeometry.TransformSourceAnchor(ToPoint(point), scale, new(translation.X, translation.Y)));

    private static Point2d ToPoint(Coordinate2 point) => new(point.X, point.Y);
    private static Coordinate2 ToRecord(Point2d point) => new(point.X, point.Y);
}
