// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/{gap_wedge,facing_trough,keep_edge}.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Ops;

/// <summary>Prepares cross sections and half-spaces for cylindrical and planar transitions.</summary>
public static class BlendTransitionOperations
{
    /// <inheritdoc cref="GapWedgeQueries.TryCreate"/>
    public static bool TryCreateGapWedge(LineSegment3d first, LineSegment3d second, GapFaceDefinition face,
        ReadOnlySpan<GapWallPlane> planes, double tolerance, [NotNullWhen(true)] out GapWedge? wedge) =>
        GapWedgeQueries.TryCreate(first, second, face, planes, tolerance, out wedge);

    /// <inheritdoc cref="FacingTroughSection.TryCreate"/>
    public static bool TryCreateFacingTrough(AnalyticSurfaceDefinition.Cylinder cylinder, Point3d near, Vector3d travel,
        Bounds3d bounds, out FacingTroughSection section) =>
        FacingTroughSection.TryCreate(cylinder, near, travel, bounds, out section);

    /// <inheritdoc cref="KeepEdgeRoundQueries.GetSection"/>
    public static KeepEdgeRoundSection? GetKeepEdgeSection(double wallLength, KeepEdgeWallFrame wall, double radius) =>
        KeepEdgeRoundQueries.GetSection(wallLength, wall, radius);
}
