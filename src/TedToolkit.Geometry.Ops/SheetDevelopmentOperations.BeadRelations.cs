// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable bead footprint and containment operations. See NOTICE.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Compares a portable bead footprint with another outline in its panel's chart.</summary>
    /// <param name="bead">The bead to position against the outline.</param>
    /// <param name="thickness">The positive finite material thickness.</param>
    /// <param name="outline">The comparison loop in the same chart.</param>
    /// <param name="clearance">The nonnegative contact distance. Negative values are treated as zero.</param>
    /// <param name="relation">The relative position of the footprint on success.</param>
    /// <param name="failure">The reason construction or classification was refused.</param>
    /// <returns>True when the two outlines can be classified.</returns>
    public static bool TryClassifyBeadFootprint(SheetBeadRecord bead, double thickness, PlanarProfileLoopRecord outline,
        double clearance, out SheetBeadRelation relation, out SheetBeadFailure failure) =>
        SheetLayout.TryClassifyBeadFootprint(ReadBead(bead), thickness, PlanarProfileConverter.ToKernel(outline),
            clearance, out relation, out failure);

    /// <summary>Tests whether a portable straight segment lies entirely in a developed material region.</summary>
    /// <param name="region">The planar material boundary and its holes.</param>
    /// <param name="segment">The straight segment in the same coordinates.</param>
    /// <returns>True if both endpoints lie in material and the segment crosses no boundary, or null if membership is unresolved.</returns>
    public static bool? IsSegmentInSheetRegion(PlanarProfileRegionRecord region, ProfileLineRecord segment) =>
        SheetLayout.IsSegmentInSheetRegion(PlanarProfileConverter.ToKernel(region), ReadFlatLine(segment));
}
