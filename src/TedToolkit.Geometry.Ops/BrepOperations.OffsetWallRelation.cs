// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the surface relation returned by solidcore-ops/src/offset_wall.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Relates two supports to a wall thickness read between the selected record faces.</summary>
    /// <param name="body">The first B-rep snapshot.</param>
    /// <param name="face">The first support face in record order.</param>
    /// <param name="other">The second snapshot, which can be the first.</param>
    /// <param name="otherFace">The support face in the second snapshot.</param>
    /// <param name="reading">The finite positive thickness measured between the faces.</param>
    /// <param name="budget">The finite positive deviation allowed in model units.</param>
    /// <param name="cancellationToken">Cancels the offset proof.</param>
    /// <returns>The wall relation and bound, or null if the supplied geometry and budget cannot establish them.</returns>
    /// <inheritdoc cref="Brep.GetOffsetWallRelation" path="/exception"/>
    public static BrepOffsetWallRelation? GetOffsetWallRelation(BrepRecord body, BrepFaceId face, BrepRecord other,
        BrepFaceId otherFace, double reading, double budget, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var first = BrepConverter.ToKernel(body);
        var second = ReferenceEquals(body, other) ? first : BrepConverter.ToKernel(other);
        return first.GetOffsetWallRelation(face, second, otherFace, reading, budget, cancellationToken);
    }
}
