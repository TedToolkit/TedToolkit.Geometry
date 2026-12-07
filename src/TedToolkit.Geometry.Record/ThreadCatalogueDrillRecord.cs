// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts portable drills from solidcore-record/src/threads.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Record;

/// <summary>The published table of a drill row.</summary>
public enum ThreadTapDrillTableRecord
{
    /// <summary>ISO 2306 table 1 for coarse metric.</summary>
    MetricCoarse,
    /// <summary>ISO 2306 table 2 for fine metric.</summary>
    MetricFine,
    /// <summary>ISO 2306 table 3 for UNC.</summary>
    Unc,
    /// <summary>ISO 2306 table 4 for UNF.</summary>
    Unf,
    /// <summary>ISO 2306 table 5 for G.</summary>
    G,
    /// <summary>ISO 2306 table 6 for Rp.</summary>
    Rp,
    /// <summary>H28 Unified drill tables.</summary>
    Handbook,
}

/// <summary>The classes supported by a published drill.</summary>
public enum ThreadTapDrillClassRecord
{
    /// <summary>ISO 2306 for every class.</summary>
    Iso2306,
    /// <summary>H28 table A3.1 for classes 1B and 2B.</summary>
    Classes1BAnd2B,
    /// <summary>H28 table A3.2 for class 3B.</summary>
    Class3B,
}

/// <summary>Where a portable catalogue tap drill comes from.</summary>
public enum ThreadTapDrillSourceRecord
{
    /// <summary>A drill from a published table.</summary>
    Table,
    /// <summary>The Pg rule.</summary>
    PgRule,
    /// <summary>A custom thread's rounded basic minor diameter.</summary>
    BasicMinorDiameter,
}

/// <summary>The handbook editions containing a printed drill row.</summary>
[Flags]
public enum ThreadTapDrillEditionsRecord
{
    /// <summary>An ISO row with no handbook edition.</summary>
    None = 0,
    /// <summary>The 1969 edition of Federal Handbook H28.</summary>
    Handbook1969 = 1,
    /// <summary>The 1991 federal Unified thread standard.</summary>
    FederalStandard1991 = 2,
}

/// <summary>The quantity of a table entry with a retained printed value.</summary>
public enum ThreadTapDrillQuantityRecord
{
    /// <summary>The percentage of thread at the drill diameter.</summary>
    PercentOfThread,
    /// <summary>The probable mean oversize of the drilled hole.</summary>
    ProbableOversize,
    /// <summary>The percentage of thread at the probable drilled hole.</summary>
    PercentAtProbableHole,
}

/// <summary>A printed drill value and the value predicted by its rule.</summary>
public readonly record struct ThreadTapDrillCorrectionRecord(ThreadTapDrillQuantityRecord Quantity, double Printed, double Rule);

/// <summary>The portable table quantities for a published tap drill.</summary>
public sealed record ThreadTableTapDrillRecord(ThreadTapDrillTableRecord Table, ThreadTapDrillClassRecord Class, ThreadUnitRecord Unit,
    double Diameter, double DiameterMillimetres, string? FractionalInchName, int? PercentOfThread, double? ProbableOversizeInches,
    double? ProbableHoleInches, double? ProbableHoleMillimetres, int? PercentAtProbableHole, bool IsMarkedOutsideIsoR235,
    ThreadTapDrillEditionsRecord Editions, ImmutableArray<ThreadTapDrillCorrectionRecord> Corrections);

/// <summary>A portable tap drill in millimetres and the published row where available.</summary>
public readonly record struct ThreadCatalogueTapDrillRecord(ThreadTapDrillSourceRecord Source, double DiameterMillimetres, ThreadTableTapDrillRecord? Published);

/// <summary>The selected tap drill, with the table and unit of its published source when present.</summary>
public readonly record struct ThreadCatalogueDefaultDrillRecord(double DiameterMillimetres, ThreadUnitRecord Unit, ThreadTapDrillTableRecord? Table);
