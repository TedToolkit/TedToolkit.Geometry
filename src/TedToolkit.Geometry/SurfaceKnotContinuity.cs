// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface continuity classifications of USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Specifies one of the two surface parameter axes.</summary>
public enum SurfaceParameterAxis
{
    /// <summary>The U parameter.</summary>
    U,

    /// <summary>The V parameter.</summary>
    V,
}

/// <summary>Ordered geometric and parametric continuity levels used for spline knot queries.</summary>
public enum SurfaceContinuityLevel
{
    /// <summary>No continuity classification is defined.</summary>
    Undefined,
    /// <summary>The positions differ, or the knot is an active endpoint.</summary>
    Discontinuous,
    /// <summary>The positions match.</summary>
    C0,
    /// <summary>The tangent direction or surface tangent plane matches.</summary>
    G1,
    /// <summary>The native ruled G1 continuity level, available as a search threshold.</summary>
    G1Ruled,
    /// <summary>Geometric continuity through the second order.</summary>
    G2,
    /// <summary>Geometric continuity through the third order.</summary>
    G3,
    /// <summary>Parametric continuity through the first derivative.</summary>
    C1,
    /// <summary>First parametric order and second geometric order.</summary>
    C1G2,
    /// <summary>First parametric order and third geometric order.</summary>
    C1G3,
    /// <summary>Parametric continuity through the second derivative.</summary>
    C2,
    /// <summary>Second parametric order and third geometric order.</summary>
    C2G3,
    /// <summary>Parametric continuity through the third derivative.</summary>
    C3,
    /// <summary>No interior knot constrains the continuity.</summary>
    Unlimited,
}

/// <summary>The knot multiplicity, guaranteed parametric order, and sampled continuity at one knot line.</summary>
/// <param name="Parameter">The distinct knot value in the active domain.</param>
/// <param name="Multiplicity">The number of occurrences in the expanded knot vector.</param>
/// <param name="GuaranteedParametricOrder">The degree minus the multiplicity for an interior knot, or null at an active endpoint.</param>
/// <param name="Level">The lowest detected continuity on the sampled isocurves.</param>
public readonly record struct SurfaceKnotContinuity(
    double Parameter, int Multiplicity, int? GuaranteedParametricOrder, SurfaceContinuityLevel Level);
