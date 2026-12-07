// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/face_surface.rs::same_surface.

namespace TedToolkit.Geometry.Ops;

public static partial class SurfaceOperations
{
    /// <inheritdoc cref="AnalyticSurfaceComparison.AreSameSurface"/>
    public static bool AreSameSurface(AnalyticSurfaceDefinition first, AnalyticSurfaceDefinition second,
        Bounds3d region, double tolerance) => AnalyticSurfaceComparison.AreSameSurface(first, second, region, tolerance);
}
