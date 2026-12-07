// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/contact.rs::flush_contact_points.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Finds planar tool face centroids whose supports are back-to-back with a face of the target.</summary>
    /// <param name="target">The portable body supplying the reference planes.</param>
    /// <param name="tool">The portable body whose face centroids are reported.</param>
    /// <inheritdoc cref="Brep.FindFlushContactPoints" path="/returns|/remarks"/>
    /// <exception cref="ArgumentNullException">A body is null.</exception>
    public static Point3d[] FindFlushContactPoints(BrepRecord target, BrepRecord tool)
    {
        ArgumentNullException.ThrowIfNull(target);
        ArgumentNullException.ThrowIfNull(tool);
        return BrepConverter.ToKernel(target).FindFlushContactPoints(BrepConverter.ToKernel(tool));
    }
}
