// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable flat-sheet contact queries. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Finds the portable line of a zero-width tear at one end of a developed bend.</summary>
    /// <param name="from">The point where the bend end meets the continuing panel tangent.</param>
    /// <param name="toward">A point along the bend end toward the ending panel.</param>
    /// <param name="depth">The cut depth back into the continuing panel.</param>
    /// <param name="anchor">The ending panel's local outline anchor.</param>
    /// <param name="along">Where the end of the bend lies along the anchor.</param>
    /// <param name="outline">The ending panel's local outline.</param>
    /// <param name="placement">The panel's rigid placement in the flat.</param>
    /// <param name="slit">The directed zero-width cut on success.</param>
    /// <returns>True when an eligible ending-panel corner reaches past the tangent.</returns>
    public static bool TryGetTearSlit(Coordinate2 from, Coordinate2 toward, double depth, SheetJointAnchorRecord anchor,
        double along, PlanarProfileLoopRecord outline, RigidTransform2dRecord placement, [NotNullWhen(true)] out ProfileLineRecord? slit)
    {
        slit = null;
        var ends = new SheetJointAnchor(anchor.Panel, ReadFlatPoint(anchor.Origin), new(anchor.Direction.X, anchor.Direction.Y));
        if (!SheetLayout.TryGetTearSlit(ReadFlatPoint(from), ReadFlatPoint(toward), depth, ends, along,
                PlanarProfileConverter.ToKernel(outline), SheetLayoutConverter.ToKernel(placement), out var cut))
            return false;
        slit = new(WriteFlatPoint(cut.Start), WriteFlatPoint(cut.End));
        return true;
    }

    /// <summary>Gets the mean of the bend zone's four flat tangent endpoints.</summary>
    /// <param name="bend">The zone in the developed sheet.</param>
    /// <returns>The center in flat coordinates.</returns>
    public static Coordinate2 GetFlatBendCenter(DevelopedSheetBendRecord bend) =>
        WriteFlatPoint(SheetLayout.GetFlatBendCenter(ReadFlatLine(bend.Near), ReadFlatLine(bend.Far)));

    /// <summary>Checks whether the given bend zones are both nondegenerate and their directions cross.</summary>
    /// <param name="first">The first zone in the developed sheet.</param>
    /// <param name="second">The other zone in the same flat coordinates.</param>
    /// <returns>True when their directions meet at a nonparallel angle.</returns>
    public static bool FlatBendDirectionsCross(DevelopedSheetBendRecord first, DevelopedSheetBendRecord second) =>
        SheetLayout.FlatBendDirectionsCross(ReadFlatLine(first.Near), ReadFlatLine(second.Near));

    /// <summary>Measures overrun and overlap across a flat bend using the supplied planar intersection.</summary>
    /// <param name="piece">The flat piece whose overrun is measured.</param>
    /// <param name="common">The regions of overlap already computed in the flat.</param>
    /// <param name="bend">The bend zone in the same coordinates.</param>
    /// <param name="result">The overrun and overlap in model units on success.</param>
    /// <returns>True when the bend direction and projected extents can be measured.</returns>
    public static bool TryMeasureFlatOverlap(PlanarProfileRegionRecord piece, ReadOnlySpan<PlanarProfileRegionRecord> common,
        DevelopedSheetBendRecord bend, out (double Overrun, double Overlap) result)
    {
        var regions = new PlanarProfileRegion[common.Length];
        for (var i = 0; i < regions.Length; i++)
            regions[i] = PlanarProfileConverter.ToKernel(common[i]);
        return SheetLayout.TryMeasureFlatOverlap(PlanarProfileConverter.ToKernel(piece), regions,
            ReadFlatLine(bend.Near), ReadFlatLine(bend.Far), out result);
    }

    /// <summary>Measures straight boundaries two regions share along and across a developed bend.</summary>
    /// <param name="first">The first flat material region.</param>
    /// <param name="second">The other flat material region.</param>
    /// <param name="bend">The bend zone supplying the reference direction.</param>
    /// <param name="result">The shared lengths in model units, along and across the bend.</param>
    /// <returns>True when the bend has a usable direction.</returns>
    public static bool TryMeasureSharedFlatEdges(PlanarProfileRegionRecord first, PlanarProfileRegionRecord second,
        DevelopedSheetBendRecord bend, out (double Along, double Across) result) =>
        SheetLayout.TryMeasureSharedFlatEdges(PlanarProfileConverter.ToKernel(first), PlanarProfileConverter.ToKernel(second),
            ReadFlatLine(bend.Near), out result);

    private static ProfileLine ReadFlatLine(ProfileLineRecord line) => new(ReadFlatPoint(line.Start), ReadFlatPoint(line.End));
    private static Point2d ReadFlatPoint(Coordinate2 point) => new(point.X, point.Y);
    private static Coordinate2 WriteFlatPoint(Point2d point) => new(point.X, point.Y);
}
