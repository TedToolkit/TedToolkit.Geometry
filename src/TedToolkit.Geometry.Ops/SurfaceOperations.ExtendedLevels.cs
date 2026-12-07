// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/extended_levels.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <inheritdoc cref="AnalyticSurfaceQueries.TryGetExtendedLevels"/>
    public static bool TryGetExtendedLevels(AnalyticSurfaceDefinition surface, Vector3d axisU, Vector3d axisV,
        ReadOnlySpan<Point3d> points, out ImmutableArray<double> levels) =>
        AnalyticSurfaceQueries.TryGetExtendedLevels(surface, axisU, axisV, points, out levels);

    /// <inheritdoc cref="AnalyticSurfaceQueries.TryGetTorusEnvelopeLevels"/>
    public static bool TryGetTorusEnvelopeLevels(Point3d center, double majorRadius, double minorRadius,
        Point3d planeOrigin, Vector3d axisU, Vector3d axisV, out ImmutableArray<double> levels) =>
        AnalyticSurfaceQueries.TryGetTorusEnvelopeLevels(center, majorRadius, minorRadius, planeOrigin, axisU, axisV, out levels);
}
