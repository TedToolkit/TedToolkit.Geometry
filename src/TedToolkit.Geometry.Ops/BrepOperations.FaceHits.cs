// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Body::face_hits_by_ray in solidcore-ops/src/measure.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Finds all forward ray meetings with the trimmed faces of a portable B-rep.</summary>
    /// <param name="record">The body to query. The returned face IDs index its face order.</param>
    /// <inheritdoc cref="Brep.FindFaceHits(Point3d, Vector3d)" path="/param|/returns|/remarks|/exception"/>
    /// <exception cref="ArgumentNullException">The record is null.</exception>
    public static BrepFaceHit[] FindFaceHits(BrepRecord record, Point3d origin, Vector3d direction)
    {
        ArgumentNullException.ThrowIfNull(record);
        return BrepConverter.ToKernel(record).FindFaceHits(origin, direction);
    }
}
