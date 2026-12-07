// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's math.rs::Transform::rigid_plane_through.

namespace TedToolkit.Geometry;

public sealed partial class PlanarSurface3d
{
    /// <summary>Returns this plane under a rigid motion, retaining its parameter scales.</summary>
    /// <param name="motion">A rigid motion supplied by the caller.</param>
    /// <returns>The mapped origin and axes as a plane with the same parameter units.</returns>
    /// <exception cref="ArgumentException">The map does not produce finite, independent plane axes and a finite origin.</exception>
    public PlanarSurface3d TransformRigid(Transform3d motion)
    {
        if (!motion.TryTransformRigidPlaneAxes(AxisU, AxisV, out var u, out var v))
            throw new ArgumentException("The motion cannot carry the plane's parameter axes.", nameof(motion));
        return new(motion.Transform(Origin), u, v);
    }
}
