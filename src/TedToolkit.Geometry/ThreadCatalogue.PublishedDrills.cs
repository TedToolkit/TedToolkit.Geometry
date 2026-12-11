// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the published and default drills in solidcore/src/threads/catalogue.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A published tap-drill table in the thread catalogue.</summary>
public enum ThreadTapDrillTable
{
    /// <summary>ISO 2306 table 1 for coarse ISO metric threads.</summary>
    MetricCoarse,
    /// <summary>ISO 2306 table 2 for fine ISO metric threads.</summary>
    MetricFine,
    /// <summary>ISO 2306 table 3 for UNC threads.</summary>
    Unc,
    /// <summary>ISO 2306 table 4 for UNF threads.</summary>
    Unf,
    /// <summary>ISO 2306 table 5 for ISO 228-1 G threads.</summary>
    G,
    /// <summary>ISO 2306 table 6 for ISO 7-1 Rp threads.</summary>
    Rp,
    /// <summary>H28 tables A3.1 and A3.2 for Unified threads.</summary>
    Handbook,
}

/// <summary>The applicability of a published drill.</summary>
public enum ThreadTapDrillClass
{
    /// <summary>The ISO 2306 drill for every class.</summary>
    Iso2306,
    /// <summary>H28 table A3.1 for classes 1B and 2B.</summary>
    Classes1BAnd2B,
    /// <summary>H28 table A3.2 for class 3B.</summary>
    Class3B,
}

/// <summary>The origin of a catalogue tap drill.</summary>
public enum ThreadTapDrillSource
{
    /// <summary>A published ISO 2306 or H28 table.</summary>
    Table,
    /// <summary>The rounded minor diameter given by the Pg rule.</summary>
    PgRule,
    /// <summary>The basic internal minor diameter of a custom thread.</summary>
    BasicMinorDiameter,
}

/// <summary>The quantities supplied for a published drill row.</summary>
public sealed record ThreadTableTapDrill(ThreadTapDrillTable Table, ThreadTapDrillClass Class, ThreadCatalogueUnit Unit,
    double Diameter, double DiameterMillimetres, string? FractionalInchName = null, int? PercentOfThread = null,
    double? ProbableOversizeInches = null, double? ProbableHoleInches = null, double? ProbableHoleMillimetres = null,
    int? PercentAtProbableHole = null, bool IsMarkedOutsideIsoR235 = false,
    UnifiedTapDrillEditions Editions = UnifiedTapDrillEditions.None, ImmutableArray<UnifiedTapDrillCorrection> Corrections = default);

/// <summary>A catalogue tap drill in millimetres, with its published row where present.</summary>
public readonly record struct ThreadCatalogueTapDrill(ThreadTapDrillSource Source, double DiameterMillimetres, ThreadTableTapDrill? Published = null);

/// <summary>The default tap drill and the entry that supplied it, where one exists.</summary>
public readonly record struct ThreadCatalogueDefaultDrill(double DiameterMillimetres, ThreadCatalogueTapDrill? Entry);

public static partial class ThreadCatalogue
{
    /// <summary>Gets the available published or explicitly tabulated-by-rule drills for a designation.</summary>
    public static bool TryGetTapDrills(string? designation, out ImmutableArray<ThreadCatalogueTapDrill> drills)
    {
        drills = [];
        if (!TryReadDesignation(designation, out var reading))
            return false;
        drills = GetTapDrills(reading);
        return true;
    }

    /// <summary>Gets the default tap drill with the table or rule entry that supplies it.</summary>
    public static bool TryGetDefaultDrill(string? designation, out ThreadCatalogueDefaultDrill drill)
    {
        drill = default;
        if (!TryReadDesignation(designation, out var reading) || !TryGetBasicDimensions(reading.Thread, out var dimensions) ||
            !TryGetDefaultTapDrill(reading.Thread, dimensions, out var diameter))
            return false;

        ThreadCatalogueTapDrill? selected = null;
        foreach (var candidate in GetTapDrills(reading))
        {
            if (Math.Abs(candidate.DiameterMillimetres - diameter) > MillimetreLookupTolerance || candidate.Published?.Class == ThreadTapDrillClass.Class3B)
                continue;
            if (candidate.Published?.Table == ThreadTapDrillTable.Handbook)
            {
                selected = candidate;
                break;
            }
            selected ??= candidate;
        }
        drill = new(diameter, selected);
        return true;
    }

    private static ImmutableArray<ThreadCatalogueTapDrill> GetTapDrills(ThreadDesignationReading reading)
    {
        var entry = reading.Thread;
        switch (GetItem(entry.Item).Family)
        {
            case ThreadCatalogueFamily.Unified when reading.IsListed && UnifiedThreadCatalogue.TryParseDesignation(entry.Designation, out var unified):
                return [.. UnifiedThreadTapDrills.GetDrills(unified).Select(row => FromUnifiedDrill(row, entry.Item))];
            case ThreadCatalogueFamily.Metric when reading.IsListed && entry.Item != ThreadCatalogueItem.Mj:
                var choice = MetricThreadGeometry.GetDefaultTapDrill(MetricThreadForm.M, entry.MajorDiameterMillimetres, entry.PitchMillimetres);
                var table = choice.Source switch
                {
                    MetricThreadTapDrillSource.IsoCoarseTable => ThreadTapDrillTable.MetricCoarse,
                    MetricThreadTapDrillSource.IsoFineTable => ThreadTapDrillTable.MetricFine,
                    _ => (ThreadTapDrillTable?)null,
                };
                if (table is not { } available)
                    return [];
                var percent = MetricThreadGeometry.GetThreadPercentage(entry.MajorDiameterMillimetres, choice.Diameter, entry.PitchMillimetres);
                var marked = available == ThreadTapDrillTable.MetricFine && entry.MajorDiameterMillimetres == 3.5 && entry.PitchMillimetres == .35;
                return [FromIsoDrill(available, choice.Diameter, (int)Math.Round(percent), marked)];
            case ThreadCatalogueFamily.Pipe when IsoPipeThreadCatalogue.TryParseDesignation(entry.Designation, out var pipe) &&
                                                 PipeThreadTapDrills.TryGetIso2306(pipe, out var pipeDrill):
                return [FromIsoDrill(pipeDrill.Iso2306Table == 5 ? ThreadTapDrillTable.G : ThreadTapDrillTable.Rp, pipeDrill.DiameterMillimetres,
                    percent: null, pipeDrill.IsMarkedOutsideIsoR235)];
            case ThreadCatalogueFamily.Pg when PgThreadCatalogue.TryParseDesignation(entry.Designation, out var pg):
                return [new(ThreadTapDrillSource.PgRule, pg.GetBasicDimensions().TapDrillDiameter)];
            case ThreadCatalogueFamily.Custom when CustomThread.TryParse(entry.Designation, out var custom, out _) &&
                                                   custom.TryGetBasicTapDrill(out var drill, out _):
                return [new(ThreadTapDrillSource.BasicMinorDiameter, drill.Diameter)];
            default:
                return [];
        }
    }

    private static ThreadCatalogueTapDrill FromUnifiedDrill(UnifiedTapDrill row, ThreadCatalogueItem item)
    {
        var (table, toleranceClass) = row.Table switch
        {
            UnifiedTapDrillTable.Iso2306 => (item == ThreadCatalogueItem.Unc ? ThreadTapDrillTable.Unc : ThreadTapDrillTable.Unf, ThreadTapDrillClass.Iso2306),
            UnifiedTapDrillTable.HandbookClass3B => (ThreadTapDrillTable.Handbook, ThreadTapDrillClass.Class3B),
            _ => (ThreadTapDrillTable.Handbook, ThreadTapDrillClass.Classes1BAnd2B),
        };
        var unit = row.DiameterInches.HasValue ? ThreadCatalogueUnit.Inch : ThreadCatalogueUnit.Millimetre;
        return new(ThreadTapDrillSource.Table, row.DiameterMillimetres,
            new(table, toleranceClass, unit, row.DiameterInches ?? row.DiameterMillimetres, row.DiameterMillimetres, row.FractionalInchName, row.PercentOfThread,
                row.ProbableOversizeInches, row.ProbableHoleInches, row.ProbableHoleMillimetres, row.PercentAtProbableHole,
                row.IsMarkedOutsideIsoR235, row.Editions, row.Corrections));
    }

    private static ThreadCatalogueTapDrill FromIsoDrill(ThreadTapDrillTable table, double diameter, int? percent, bool absentFromIsoR235 = false) =>
        new(ThreadTapDrillSource.Table, diameter, new(table, ThreadTapDrillClass.Iso2306, ThreadCatalogueUnit.Millimetre, diameter, diameter,
            PercentOfThread: percent, IsMarkedOutsideIsoR235: absentFromIsoR235, Corrections: []));
}
