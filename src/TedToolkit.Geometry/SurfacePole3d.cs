// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the SMLib surface-side and singular-direction representations.

namespace TedToolkit.Geometry;

/// <summary>Identifies sides of the active surface parameter rectangle.</summary>
[Flags]
public enum SurfaceBoundarySides
{
    /// <summary>No side.</summary>
    None = 0,
    /// <summary>The boundary at minimum U, along which V varies.</summary>
    MinimumU = 1,
    /// <summary>The boundary at minimum V, along which U varies.</summary>
    MinimumV = 2,
    /// <summary>The boundary at maximum U, along which V varies.</summary>
    MaximumU = 4,
    /// <summary>The boundary at maximum V, along which U varies.</summary>
    MaximumV = 8,
    /// <summary>All four boundaries of the active parameter rectangle.</summary>
    All = MinimumU | MinimumV | MaximumU | MaximumV,
}

/// <summary>Identifies the directions of vanishing or nearly vanishing surface partials.</summary>
[Flags]
public enum SurfaceSingularDirections
{
    /// <summary>Neither parameter direction is singular.</summary>
    None = 0,
    /// <summary>The U direction is singular, which can occur on a constant-V pole side.</summary>
    U = 1,
    /// <summary>The V direction is singular, which can occur on a constant-U pole side.</summary>
    V = 2,
    /// <summary>Both parameter directions are singular at the point.</summary>
    Both = U | V,
}

/// <summary>Describes one sampled exact or approximate pole side.</summary>
/// <param name="Side">The constant-parameter boundary that contains the pole.</param>
/// <param name="IsExact">Whether the boundary meets the scaled exact-pole tolerance.</param>
/// <param name="Parameters">The midpoint of the boundary in UV coordinates.</param>
/// <param name="Position">The Cartesian point evaluated at the boundary midpoint.</param>
/// <param name="Normal">The unit local normal at the midpoint, if requested and available.</param>
public readonly record struct SurfacePole3d(
    SurfaceBoundarySides Side, bool IsExact, Point2d Parameters, Point3d Position, Vector3d? Normal);
