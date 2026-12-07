// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Template in solidcore/src/topology/brep/primitive_outward.rs.

namespace TedToolkit.Geometry;

/// <summary>An ideal solid against which a modeled B-rep can be certified.</summary>
/// <param name="Frame">The placement and axes of the ideal solid.</param>
public abstract record BrepPrimitiveTemplate(Frame3d Frame)
{
    /// <summary>A box in the positive octant of its corner frame.</summary>
    /// <param name="Frame">The minimum corner and its axes.</param>
    /// <param name="Length">The positive extent along X.</param>
    /// <param name="Width">The positive extent along Y.</param>
    /// <param name="Height">The positive extent along Z.</param>
    public sealed record Box(Frame3d Frame, double Length, double Width, double Height) : BrepPrimitiveTemplate(Frame);

    /// <summary>A cylinder extending along positive Z from its base.</summary>
    /// <param name="Frame">The center of the base and its axes.</param>
    /// <param name="Radius">The positive circular radius.</param>
    /// <param name="Height">The positive axial height.</param>
    public sealed record Cylinder(Frame3d Frame, double Radius, double Height) : BrepPrimitiveTemplate(Frame);

    /// <summary>A sphere with its polar axis along Z.</summary>
    /// <param name="Frame">The center, polar axis and zero-longitude direction.</param>
    /// <param name="Radius">The positive radius.</param>
    public sealed record Sphere(Frame3d Frame, double Radius) : BrepPrimitiveTemplate(Frame);

    /// <summary>A ring torus about Z.</summary>
    /// <param name="Frame">The center, axis and zero-longitude direction.</param>
    /// <param name="MajorRadius">The radius of the central circle, greater than the minor radius.</param>
    /// <param name="MinorRadius">The positive radius of the generating circle.</param>
    public sealed record Torus(Frame3d Frame, double MajorRadius, double MinorRadius) : BrepPrimitiveTemplate(Frame);
}
