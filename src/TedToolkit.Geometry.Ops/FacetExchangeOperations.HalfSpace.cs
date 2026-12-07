// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts HalfSpacePlane in SolidCore's faceted_exchange/decode_geometry.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class FacetExchangeOperations
{
    /// <summary>Creates a finite rectangular prism covering the chosen side of a half-space inside the source bounds.</summary>
    /// <param name="halfSpace">The source plane and its inward direction.</param>
    /// <param name="bounds">The bounds being clipped.</param>
    /// <param name="padding">The extra distance around the projected bounds in source units.</param>
    /// <param name="slab">The rectangular section and sweep placement on success.</param>
    /// <param name="reverseSide">Whether the slab covers the side opposite the inward direction.</param>
    /// <returns>True if the normal is usable and the chosen side intersects the interior of the bounds.</returns>
    public static bool TryCreateHalfSpaceSlab(FacetHalfSpaceRecord halfSpace, FacetMeshBoundsRecord bounds, double padding,
        [NotNullWhen(true)] out RecoveredFacetPrismRecord? slab, bool reverseSide = false)
    {
        slab = WritePrism(ReadHalfSpace(halfSpace).Slab(ReadBounds(bounds), reverseSide, padding));
        return slab is not null;
    }

    /// <summary>Extrudes a polygonal half-space boundary far enough to cover the supplied bounds.</summary>
    /// <param name="halfSpace">The plane that trims the tool.</param>
    /// <param name="placement">The polygon's sweep placement.</param>
    /// <param name="boundary">The polygon corners in placement coordinates.</param>
    /// <param name="bounds">The bounds being clipped.</param>
    /// <param name="padding">The extra distance around the projections in source units.</param>
    /// <param name="prism">The bounded prism descriptor on success.</param>
    /// <param name="needsPlaneClip">True if the plane crosses the prism obliquely and must still clip the tool.</param>
    /// <returns>True if the resulting sweep interval has a depth of at least 1e-6 source units.</returns>
    public static bool TryCreateBoundedHalfSpacePrism(FacetHalfSpaceRecord halfSpace, FacetPlacementRecord placement,
        ReadOnlySpan<Coordinate2> boundary, FacetMeshBoundsRecord bounds, double padding,
        [NotNullWhen(true)] out RecoveredFacetPrismRecord? prism, out bool needsPlaneClip)
    {
        var ring = new Point2d[boundary.Length];
        for (var i = 0; i < ring.Length; i++)
            ring[i] = new(boundary[i].X, boundary[i].Y);
        var plan = ReadHalfSpace(halfSpace).BoundedPrism(ReadPlacement(placement), ring, ReadBounds(bounds), padding);
        prism = WritePrism(plan?.Prism);
        needsPlaneClip = plan?.NeedsPlaneClip ?? false;
        return prism is not null;
    }

    private static FacetHalfSpace ReadHalfSpace(FacetHalfSpaceRecord halfSpace) =>
        new(new(halfSpace.Origin.X, halfSpace.Origin.Y, halfSpace.Origin.Z), Vector(halfSpace.Inward));

    private static Bounds3d ReadBounds(FacetMeshBoundsRecord bounds) =>
        new(new Point3d(bounds.Min.X, bounds.Min.Y, bounds.Min.Z), new Point3d(bounds.Max.X, bounds.Max.Y, bounds.Max.Z));
}
