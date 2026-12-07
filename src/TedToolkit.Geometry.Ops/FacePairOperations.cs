// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/face_pair.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Ops;

/// <summary>Measures walls from the analytic supports and material sides of their faces.</summary>
public static class FacePairOperations
{
    /// <inheritdoc cref="FacePairQueries.FindPlanarWall"/>
    public static PlanarWallPair? FindPlanarWall(Plane3d first, Plane3d second) => FacePairQueries.FindPlanarWall(first, second);

    /// <inheritdoc cref="FacePairQueries.FindDraftedWall"/>
    public static DraftedWallPair? FindDraftedWall(Plane3d first, Plane3d second) => FacePairQueries.FindDraftedWall(first, second);

    /// <inheritdoc cref="FacePairQueries.GetDraftedThickness"/>
    public static ImmutableArray<double> GetDraftedThickness(Plane3d first, Plane3d second, ReadOnlySpan<Point3d> points) =>
        FacePairQueries.GetDraftedThickness(first, second, points);

    /// <inheritdoc cref="FacePairQueries.GetDraftedThicknessGradient"/>
    public static Vector3d GetDraftedThicknessGradient(Plane3d first, Plane3d second) =>
        FacePairQueries.GetDraftedThicknessGradient(first, second);

    /// <inheritdoc cref="FacePairQueries.GetDraftedContactOffset"/>
    public static double GetDraftedContactOffset(double maximumThickness, double angleRadians) =>
        FacePairQueries.GetDraftedContactOffset(maximumThickness, angleRadians);

    /// <inheritdoc cref="FacePairQueries.Inset"/>
    public static Plane3d Inset(Plane3d plane, double distance) => FacePairQueries.Inset(plane, distance);

    /// <inheritdoc cref="FacePairQueries.FindCylindricalWall"/>
    public static CylindricalWallPair? FindCylindricalWall(OrientedCylinderFace first, OrientedCylinderFace second) =>
        FacePairQueries.FindCylindricalWall(first, second);

    /// <inheritdoc cref="FacePairQueries.IsMaterialTowardAxis"/>
    public static bool IsMaterialTowardAxis(Point3d axisOrigin, Vector3d axis, Point3d point, Vector3d outward) =>
        FacePairQueries.IsMaterialTowardAxis(axisOrigin, axis, point, outward);

    /// <inheritdoc cref="FacePairQueries.GetCylinderDirections"/>
    public static ImmutableArray<Vector3d> GetCylinderDirections(Vector3d axis, Vector3d tangent) =>
        FacePairQueries.GetCylinderDirections(axis, tangent);

    /// <inheritdoc cref="FacePairQueries.ProjectAxialRange"/>
    public static ParameterInterval ProjectAxialRange(Point3d targetOrigin, Vector3d targetAxis, Point3d sourceOrigin, Vector3d sourceAxis,
        ParameterInterval sourceRange) => FacePairQueries.ProjectAxialRange(targetOrigin, targetAxis, sourceOrigin, sourceAxis, sourceRange);
}
