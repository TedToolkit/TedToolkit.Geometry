// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the input validation in SmApiCreateCircle, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public readonly partial record struct Circle3d
{
    /// <summary>Creates a regular circle parallel to the world XY plane under the native circle factory bounds.</summary>
    /// <param name="center">The center within the native coordinate range of ±1e18.</param>
    /// <param name="radius">The radius, greater than 1e-12.</param>
    /// <param name="circle">The circle on success, otherwise the default value.</param>
    /// <returns>Whether the radius and all four XY extents are finite, in range, and distinct from the center along their axis.</returns>
    public static bool TryCreate(Point3d center, double radius, out Circle3d circle)
    {
        circle = default;
        if (!PlanarConic.TryCreateWorldXYFrame(center, radius, radius, out var frame))
            return false;
        circle = new(frame, radius);
        return true;
    }
}

public sealed partial class BSplineCurve
{
    /// <summary>Creates a closed quadratic NURBS circle parallel to the world XY plane.</summary>
    /// <param name="center">The center within the native coordinate range of ±1e18.</param>
    /// <param name="radius">The radius, greater than 1e-12.</param>
    /// <param name="curve">The curve on success, otherwise null.</param>
    /// <returns>Whether the circle meets the regular-circle input bounds.</returns>
    public static bool TryCreateCircle(Point3d center, double radius, [NotNullWhen(true)] out BSplineCurve? curve)
    {
        curve = null;
        if (!Circle3d.TryCreate(center, radius, out var circle))
            return false;
        curve = circle.ToBSplineCurve();
        return true;
    }
}
