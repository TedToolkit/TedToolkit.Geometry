// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's portable corner-tail edits. See NOTICE.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Offsets the continuation of a straight flange side past a shared corner.</summary>
    /// <param name="region">The flat panel boundary and holes.</param>
    /// <param name="origin">The base of the straight side.</param>
    /// <param name="direction">The side's unit direction from the base.</param>
    /// <param name="rise">The original length of the full side.</param>
    /// <param name="start">The distance from the base where the setback begins.</param>
    /// <param name="inward">The unit direction into the panel across the side.</param>
    /// <param name="distance">The distance of the setback.</param>
    /// <param name="edited">The edited portable region and its outer contour history on success.</param>
    /// <returns>True when the side and its straight neighbour admit the step.</returns>
    public static bool TrySetBackCornerTail(PlanarProfileRegionRecord region, Coordinate2 origin, Coordinate2 direction,
        double rise, double start, Coordinate2 inward, double distance, [NotNullWhen(true)] out SheetCornerTailEditRecord? edited)
    {
        edited = null;
        if (!SheetLayout.TrySetBackCornerTail(PlanarProfileConverter.ToKernel(region), ReadFlatPoint(origin),
                new(direction.X, direction.Y), rise, start, new(inward.X, inward.Y), distance, out var result))
            return false;
        edited = WriteCornerTailEdit(result);
        return true;
    }

    /// <summary>Restores an earlier step on a flange side and applies a new setback to that side.</summary>
    /// <param name="region">The flat panel boundary with any previous step still present.</param>
    /// <param name="edge">The endpoints of the shared side in the flat chart.</param>
    /// <param name="anchor">The bend's origin and unit direction.</param>
    /// <param name="bendLength">The bend length along the anchor.</param>
    /// <param name="oldCut">The previous setback distance.</param>
    /// <param name="newCut">The requested setback distance.</param>
    /// <param name="edited">The edited portable region and its outer contour history on success.</param>
    /// <param name="refusal">The reason a matching continuation could not be edited.</param>
    /// <returns>True for a verified step edit or a side without a continuation to set back.</returns>
    public static bool TryRetargetCornerTail(PlanarProfileRegionRecord region, ProfileLineRecord edge, SheetJointAnchorRecord anchor,
        double bendLength, double oldCut, double newCut, [NotNullWhen(true)] out SheetCornerTailEditRecord? edited,
        out SheetCornerTailRefusal refusal)
    {
        edited = null;
        var kernelAnchor = new SheetJointAnchor(anchor.Panel, ReadFlatPoint(anchor.Origin), new(anchor.Direction.X, anchor.Direction.Y));
        if (!SheetLayout.TryRetargetCornerTail(PlanarProfileConverter.ToKernel(region), ReadFlatLine(edge), kernelAnchor,
                bendLength, oldCut, newCut, out var result, out refusal))
            return false;
        edited = WriteCornerTailEdit(result);
        return true;
    }

    private static SheetCornerTailEditRecord WriteCornerTailEdit(SheetCornerTailEdit edit) =>
        new(PlanarProfileConverter.ToRecord(edit.Region), [.. edit.OuterParents.Select(WriteParents)]);

    private static ImmutableArray<SheetCornerTailParentRecord>? WriteParents(ImmutableArray<SheetCornerTailParent>? parents) =>
        parents is { } set ? [.. set.Select(parent => new SheetCornerTailParentRecord(parent.Segment, parent.IsWhole))] : null;
}
