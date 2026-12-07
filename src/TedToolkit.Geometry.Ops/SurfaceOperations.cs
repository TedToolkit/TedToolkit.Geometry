// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's solidcore-ops/src/axial_section.rs.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Geometry operations on portable surface records.</summary>
public static partial class SurfaceOperations
{
    /// <inheritdoc cref="CylinderWallFrame.TryCreate"/>
    public static bool TryGetCylinderWallFrame(Coordinate3 planeNormal, Coordinate3 axisToPlane, Coordinate3 axis,
        double radius, bool isExteriorWall, double tolerance, out CylinderWallFrame frame) =>
        CylinderWallFrame.TryCreate(new(planeNormal.X, planeNormal.Y, planeNormal.Z),
            new(axisToPlane.X, axisToPlane.Y, axisToPlane.Z), new(axis.X, axis.Y, axis.Z),
            radius, isExteriorWall, tolerance, out frame);

    /// <inheritdoc cref="SurfaceIntersections.IsAxialSectionPlane"/>
    public static bool IsAxialSectionPlane(SurfaceRecord surface, Plane3d plane, ReadOnlySpan<Point3d> extent, double tolerance) =>
        ReadAxialSupport(surface) is { } support && SurfaceIntersections.IsAxialSectionPlane(support, plane, extent, tolerance);

    /// <inheritdoc cref="SurfaceIntersections.TryGetAxialSection"/>
    public static bool TryGetAxialSection(SurfaceRecord surface, Plane3d plane, ReadOnlySpan<Point3d> extent,
        ReadOnlySpan<Point3d> boundaryCrossings, Func<Point3d, bool> contains,
        [NotNullWhen(true)] out ICurve3d[]? pieces, double tolerance)
    {
        ArgumentNullException.ThrowIfNull(contains);
        pieces = null;
        return ReadAxialSupport(surface) is { } support &&
            SurfaceIntersections.TryGetAxialSection(support, plane, extent, boundaryCrossings, contains, out pieces, tolerance);
    }

    private static ISurface3d? ReadAxialSupport(SurfaceRecord surface)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return surface is CylinderSurfaceRecord or ConeSurfaceRecord or SphereSurfaceRecord or TorusSurfaceRecord or ToroidalSurfaceRecord
            ? SurfaceConverter.ToKernel(surface) : null;
    }
}
