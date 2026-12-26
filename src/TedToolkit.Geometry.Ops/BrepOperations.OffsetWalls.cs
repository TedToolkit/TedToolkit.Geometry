// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic support proof used by solidcore-ops/src/offset_wall.rs.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Measures two analytic face supports by their local record face IDs.</summary>
    /// <param name="body">The first B-rep snapshot.</param>
    /// <param name="face">The first support face.</param>
    /// <param name="other">The second snapshot, which may be the first.</param>
    /// <param name="otherFace">The support face in the second snapshot.</param>
    /// <returns>The nominal thickness or null where the analytic geometry gives no offset.</returns>
    /// <inheritdoc cref="Brep.GetAnalyticOffsetThickness" path="/exception"/>
    public static double? GetAnalyticOffsetThickness(BrepRecord body, BrepFaceId face, BrepRecord other, BrepFaceId otherFace)
    {
        var first = BrepConverter.ToKernel(body);
        var second = ReferenceEquals(body, other) ? first : BrepConverter.ToKernel(other);
        return first.GetAnalyticOffsetThickness(face, second, otherFace);
    }

    /// <summary>Checks two analytic record supports against a measured wall thickness.</summary>
    /// <param name="body">The first B-rep snapshot.</param>
    /// <param name="face">The first support face.</param>
    /// <param name="other">The second snapshot, which may be the first.</param>
    /// <param name="otherFace">The support face in the second snapshot.</param>
    /// <param name="reading">The measured thickness in model units.</param>
    /// <param name="budget">The positive limit for both reading error and alignment deviation.</param>
    /// <returns>The nominal thickness and its bound when both tests pass, or null otherwise.</returns>
    /// <inheritdoc cref="Brep.GetAnalyticOffsetRelation" path="/exception"/>
    public static (double Thickness, double Bound)? GetAnalyticOffsetRelation(BrepRecord body, BrepFaceId face,
        BrepRecord other, BrepFaceId otherFace, double reading, double budget)
    {
        var first = BrepConverter.ToKernel(body);
        var second = ReferenceEquals(body, other) ? first : BrepConverter.ToKernel(other);
        return first.GetAnalyticOffsetRelation(face, second, otherFace, reading, budget);
    }

    /// <summary>Revolves the generator halfway through the selected analytic wall into a sheet record.</summary>
    /// <param name="body">The source B-rep snapshot.</param>
    /// <param name="face">The outward support face in record order.</param>
    /// <param name="span">Additional faces spanning the axial extent of the wall.</param>
    /// <param name="inside">The point in the wall used to select its local support position.</param>
    /// <param name="thickness">The finite positive wall thickness in model units.</param>
    /// <returns>The complete mid-surface sheet and its interior witness, or null for an unresolved support.</returns>
    /// <inheritdoc cref="Brep.CreateAnalyticWallMidSurface" path="/exception"/>
    public static (BrepRecord Sheet, Coordinate3 Midpoint)? CreateAnalyticWallMidSurface(BrepRecord body, BrepFaceId face,
        ReadOnlySpan<BrepFaceId> span, Coordinate3 inside, double thickness)
    {
        var result = BrepConverter.ToKernel(body).CreateAnalyticWallMidSurface(face, span, new(inside.X, inside.Y, inside.Z), thickness);
        return result is { } wall ? (BrepConverter.ToRecord(wall.Sheet), new(wall.Midpoint.X, wall.Midpoint.Y, wall.Midpoint.Z)) : null;
    }
}
