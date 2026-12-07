// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the body reflection in SolidCore's topology/brep/mirror.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Reflects this B-rep across a plane.</summary>
    /// <param name="plane">A finite point and unit normal defining the mirror plane.</param>
    /// <returns>A reflected snapshot with the same topology IDs and geometric tolerances.</returns>
    /// <remarks>Face use orientations and radial order are reversed to preserve the material sides of the shell.</remarks>
    /// <exception cref="ArgumentException">The plane does not define a finite reflection.</exception>
    /// <exception cref="ArithmeticException">A reflected geometry value exceeds the finite range.</exception>
    public Brep Mirror(Plane3d plane)
    {
        if (!plane.IsValid)
            throw new ArgumentException("A mirror plane requires a finite origin and unit normal.", nameof(plane));
        return Transform(Transform3d.CreatePlaneReflection(plane.Origin, plane.Normal), preserveTolerances: true);
    }
}
