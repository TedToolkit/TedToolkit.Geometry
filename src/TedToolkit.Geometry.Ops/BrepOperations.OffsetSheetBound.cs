// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/offset_wall.rs::offset_sheet_bound.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class BrepOperations
{
    /// <summary>Proves an inward sheet offset against the complete surface rectangles in two snapshots.</summary>
    /// <param name="body">The wall body.</param>
    /// <param name="face">The wall face ID in record order.</param>
    /// <param name="sheet">The proposed offset sheet.</param>
    /// <param name="sheetFace">The candidate face ID in sheet record order.</param>
    /// <param name="depth">The finite positive inward displacement in model units.</param>
    /// <param name="budget">The finite positive maximum allowed deviation in model units.</param>
    /// <param name="cancellationToken">Cancels fitting and proof.</param>
    /// <returns>The certified upper bound, or null if the budget or representation prevents the proof.</returns>
    /// <inheritdoc cref="Brep.GetOffsetSheetBound" path="/exception"/>
    public static double? GetOffsetSheetBound(BrepRecord body, BrepFaceId face, BrepRecord sheet, BrepFaceId sheetFace,
        double depth, double budget, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var source = BrepConverter.ToKernel(body);
        var candidate = ReferenceEquals(body, sheet) ? source : BrepConverter.ToKernel(sheet);
        return source.GetOffsetSheetBound(face, candidate, sheetFace, depth, budget, cancellationToken);
    }
}
