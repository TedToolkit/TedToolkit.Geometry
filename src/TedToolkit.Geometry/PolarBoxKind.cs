// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPolarBoxState in SmPolarBox.h, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Describes the set of directions represented by a polar box.</summary>
public enum PolarBoxKind
{
    /// <summary>No direction has been included.</summary>
    Empty,

    /// <summary>A single direction with an explicitly supplied basis axis.</summary>
    PointWithBasis,

    /// <summary>A single direction with a basis that can be reoriented by inclusion.</summary>
    Point,

    /// <summary>A circular arc on the unit sphere.</summary>
    Arc,

    /// <summary>A patch on the unit sphere bounded by two angular intervals.</summary>
    Region,

    /// <summary>The full unit sphere.</summary>
    Unbounded,
}
