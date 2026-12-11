// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the separate publisher collection and handbook series in solidcore/src/threads/buttress/oracle.rs.

using System.Globalization;
using NumberCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Number;
using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;

namespace TedToolkit.Geometry.Tests;

internal sealed class ButtressThreadOracleTests
{
    [Test]
    [Arguments(ThreadCatalogueItem.ButtressInch, "Buttress, inch (ANSI B1.9)", 237)]
    [Arguments(ThreadCatalogueItem.ButtressMetric, "Buttress, metric (DIN 513)", 174)]
    public async Task Catalogue_should_match_preferred_sizes_and_the_stored_pitch_dimensions(ThreadCatalogueItem item, string name, int count)
    {
        var actual = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").Where(row => row["item"] == name).ToArray();
        var rows = CatalogueRows(item).ToArray();
        await Assert.That(actual.Length).IsEqualTo(count);
        await Assert.That(rows.Length).IsEqualTo(actual.Length);
        for (var i = 0; i < rows.Length; i++)
            await rows[i].Check(actual[i]);
    }

    internal static IEnumerable<ThreadOracleRow> CatalogueRows(ThreadCatalogueItem item)
    {
        var name = ThreadCatalogue.GetItem(item).Name;
        foreach (var entry in ThreadCatalogue.GetEntries(item))
        {
            if (!ButtressThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                throw new InvalidDataException(entry.Designation);
            var inch = size.Series == ButtressThreadSeries.Inch;
            var d = inch ? Round(size.MajorDiameter * 25.4, 4) : size.MajorDiameter;
            var p = size.ThreadsPerInch is { } tpi ? Round(25.4 / tpi.Value, 5) : size.MetricPitch!.Value.Millimetres;
            var designation = size.ToString();
            var row = new ThreadOracleRow($"{name}|{designation}");
            row.Add("group", new TextCell("3. Power transmission and motion threads"));
            row.Add("item", new TextCell(name));
            row.Add("designation", new TextCell(designation));
            row.Add("nominal", new TextCell(size.Nominal));
            row.Add("major_diameter_mm", new NumberCell(d));
            row.Add("pitch_mm", new NumberCell(p));
            row.Add("tpi", ThreadOracleCell.OptionalNumber(size.ThreadsPerInch?.Value));
            row.Add("pitch_diameter_mm", new NumberCell(Round(d - (inch ? .6 : .75) * p, 4)));
            row.Add("minor_diameter_internal_mm", new NumberCell(Round(d - (inch ? 1.2 : 1.5) * p, 4)));
            row.Add("root_diameter_external_mm", new NumberCell(Round(d - (inch ? 1.32542 : 2 * .86777) * p, 4)));
            row.Add("major_diameter_internal_mm", ThreadOracleCell.OptionalNumber(inch ? Round(d + .12542 * p, 4) : null));
            row.Add("dimensions_from", new TextCell("formula"));
            row.Add("class_limits_in", new TextCell(inch ? "limits-buttress.csv" : ""));
            row.Add("source_family", new TextCell("buttress"));
            row.Add("series", new TextCell(inch ? "ansi_b1_9_preferred" : "din513_s"));
            row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
            yield return row;
        }
    }

    [Test]
    public async Task Limits_should_merge_collected_and_preferred_sizes_and_publish_the_h28_source()
    {
        var actual = ThreadOracleCsv.Read("solidcore-buttress-limits.csv").ToArray();
        var sizes = ButtressThreadCatalogue.GetSizes(ButtressThreadSeries.Inch);
        var collected = new List<ButtressThreadSize>();
        foreach (var (sixteenths, pitches) in PublisherPitches)
        foreach (var pitch in pitches)
        {
            await Assert.That(ButtressThreadTpi.TryFromValue(pitch, out var tpi)).IsTrue();
            await Assert.That(ButtressThreadCatalogue.TryCreateInch((uint)sixteenths * 625, tpi, out var size)).IsTrue();
            collected.Add(size);
        }
        await Assert.That(collected.Count).IsEqualTo(61);
        var outside = collected.Except(sizes).ToArray();
        await Assert.That(outside.Length).IsEqualTo(1);
        await Assert.That(outside[0].ToString()).IsEqualTo("3/4-20 BUTT");
        await Assert.That(actual.Length).IsEqualTo(1428);
        var i = 0;
        foreach (var size in outside.Concat(sizes))
        foreach (var fit in size.AvailableClasses)
        foreach (var side in new[] { ThreadSide.External, ThreadSide.Internal })
        {
            var limits = size.GetClassLimits(fit, side);
            var inches = limits.Diameters;
            await Assert.That(inches.TryConvertInchesToMillimetres(out var mm)).IsTrue();
            var series = size.IsListed ? "ansi_b1_9_preferred" : "ansi_b1_9_inch";
            var designation = size.ToString();
            var sideName = side == ThreadSide.External ? "external" : "internal";
            var fitName = ((int)fit).ToString(CultureInfo.InvariantCulture);
            var row = new ThreadOracleRow($"{series}|{designation}|{fitName}|{sideName}");
            row.Add("family_id", new TextCell("buttress"));
            row.Add("series", new TextCell(series));
            row.Add("designation", new TextCell(designation));
            row.Add("class", new TextCell(fitName));
            row.Add("side", new TextCell(sideName));
            row.Add("allowance_in", ThreadOracleCell.OptionalNumber(side == ThreadSide.External ? limits.Tolerances.Allowance : null));
            AddLimit("major_max", inches.Major.Maximum, mm.Major.Maximum);
            AddLimit("major_min", inches.Major.Minimum, mm.Major.Minimum);
            AddLimit("pitch_max", inches.Pitch.Maximum, mm.Pitch.Maximum);
            AddLimit("pitch_min", inches.Pitch.Minimum, mm.Pitch.Minimum);
            AddLimit("minor_max", inches.Minor.Maximum, mm.Minor.Maximum);
            AddLimit("minor_min", inches.Minor.Minimum, mm.Minor.Minimum);
            row.Add("length_of_engagement_basis", new TextCell("ten pitches"));
            row.Add("tolerances_from", new ThreadOracleCell.Provenance(limits.Tolerances.IsFromTable ? ThreadLimitProvenance.Table : ThreadLimitProvenance.Formula));
            row.Add("note", new TextCell(Note(limits.Tolerances, fitName)));
            await row.Check(actual[i++]);

            void AddLimit(string stem, double? value, double? converted)
            {
                row.Add(stem + "_in", ThreadOracleCell.OptionalNumber(value));
                row.Add(stem + "_mm", ThreadOracleCell.OptionalNumber(converted));
            }
        }
        await Assert.That(i).IsEqualTo(actual.Length);
    }

    private static string Note(ButtressThreadTolerances tolerance, string fitName)
    {
        var parts = new List<string>();
        if (tolerance.PitchOrigin.Source == ButtressToleranceSource.MisprintNotFollowed)
            parts.Add(tolerance.PitchOrigin.Cell!.Value.Reason);
        if (tolerance.PitchOrigin.Source == ButtressToleranceSource.NotPrinted)
        {
            var outside = tolerance.PitchOrigin.IsSuggested == true ? string.Empty :
                $" ({tolerance.Pitch} threads per inch is not among the pitches it suggests for this range)";
            parts.Add($"the handbook's table of class {fitName} tolerances has no value for this diameter range and pitch{outside}; its formula is worked out");
        }
        if (tolerance.AllowanceOrigin.Source == ButtressToleranceSource.NotPrinted)
            parts.Add("the allowance likewise");
        return string.Join("; ", parts);
    }

    // Pairs included by the independent publisher, in sixteenths of an inch and threads per inch.
    private static readonly (int Sixteenths, int[] ThreadsPerInch)[] PublisherPitches =
    [
        (8, [12, 16, 20]), (10, [12, 16, 20]), (12, [12, 16, 20]), (14, [10, 12, 16]),
        (16, [10, 12, 16]), (20, [8, 10, 12]), (22, [8, 10, 12]), (24, [8, 10, 12]),
        (28, [6, 8, 10]), (32, [4, 6, 8, 10]), (36, [6, 8, 10]), (40, [6, 8, 10]),
        (44, [5, 6, 8]), (48, [5, 6, 8]), (56, [5, 6, 8]), (64, [5, 6, 8]),
        (72, [4, 5, 6]), (80, [4, 5, 6]), (88, [4, 5, 6]), (96, [4, 5, 6]),
    ];

    private static double Round(double value, int places) => ThreadNumberRounding.TryRoundToEven(value, places, out var rounded)
        ? rounded : throw new InvalidDataException("The listed buttress thread dimensions are finite.");
}
