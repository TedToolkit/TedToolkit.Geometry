// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/placed_copy.rs::placed_directions.

namespace TedToolkit.Geometry;

public readonly partial record struct Transform3d
{
    /// <summary>Applies the linear part of this mapping to a span of directions in place.</summary>
    /// <param name="directions">The directions to transform without translation.</param>
    public void TransformDirections(Span<Vector3d> directions)
    {
        for (var i = 0; i < directions.Length; i++)
            directions[i] = Transform(directions[i]);
    }
}
