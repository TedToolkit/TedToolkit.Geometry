// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the geometric fields of SolidCore's portable bead_outline. See NOTICE.

using System.Diagnostics.CodeAnalysis;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class SheetDevelopmentOperations
{
    /// <summary>Maps a portable bead's footprint and centerline into the developed sheet.</summary>
    /// <param name="fold">The geometry of the folded sheet and its flat panel placements.</param>
    /// <param name="bead">The bead in its panel's authored chart.</param>
    /// <param name="thickness">The positive finite thickness of the sheet.</param>
    /// <param name="mirror">Whether to reflect the flat coordinates across the X axis.</param>
    /// <param name="developed">The portable flat outline and crown dimensions on success.</param>
    /// <param name="failure">Why the bead's geometry or placement was refused.</param>
    /// <returns>True when the bead section and placement can be evaluated.</returns>
    public static bool TryDevelopBead(SheetFold fold, SheetBeadRecord bead, double thickness, bool mirror,
        [NotNullWhen(true)] out DevelopedSheetBeadRecord? developed, out SheetBeadFailure failure)
    {
        developed = null;
        if (!SheetLayout.TryDevelopBead(fold, ReadBead(bead), thickness, mirror, out var outline, out failure))
            return false;
        developed = new([.. outline.Footprint.Select(WriteFlatPoint)],
            new(WriteFlatPoint(outline.Centerline.Start), WriteFlatPoint(outline.Centerline.End)), outline.CrownWidth, outline.CrownLength);
        return true;
    }
}
