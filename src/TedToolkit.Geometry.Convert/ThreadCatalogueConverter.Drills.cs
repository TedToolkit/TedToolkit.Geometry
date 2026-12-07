// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts tap-drill conversion from solidcore-convert/src/threads.rs.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert;

public static partial class ThreadCatalogueConverter
{
    /// <summary>Writes a published or rule-selected tap drill as a portable record.</summary>
    public static ThreadCatalogueTapDrillRecord ToRecord(ThreadCatalogueTapDrill drill) => new((ThreadTapDrillSourceRecord)drill.Source,
        drill.DiameterMillimetres, drill.Published is { } row ? ToRecord(row) : null);

    /// <summary>Writes the default tap drill and the table and unit of its published source.</summary>
    public static ThreadCatalogueDefaultDrillRecord ToRecord(ThreadCatalogueDefaultDrill drill)
    {
        return drill.Entry?.Published is { } row
            ? new(drill.DiameterMillimetres, (ThreadUnitRecord)row.Unit, (ThreadTapDrillTableRecord)row.Table)
            : new(drill.DiameterMillimetres, ThreadUnitRecord.Millimetre, null);
    }

    private static ThreadTableTapDrillRecord ToRecord(ThreadTableTapDrill row) => new((ThreadTapDrillTableRecord)row.Table,
        (ThreadTapDrillClassRecord)row.Class, (ThreadUnitRecord)row.Unit, row.Diameter, row.DiameterMillimetres, row.FractionalInchName,
        row.PercentOfThread, row.ProbableOversizeInches, row.ProbableHoleInches, row.ProbableHoleMillimetres, row.PercentAtProbableHole,
        row.IsMarkedOutsideIsoR235, (ThreadTapDrillEditionsRecord)row.Editions, row.Corrections.IsDefault ? [] :
        [.. row.Corrections.Select(cell => new ThreadTapDrillCorrectionRecord((ThreadTapDrillQuantityRecord)cell.Quantity, cell.Printed, cell.Rule))]);
}
