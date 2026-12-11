// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two database views in solidcore/src/threads/unified/oracle.rs.

using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;
using NumberCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Number;

namespace TedToolkit.Geometry.Tests;

internal sealed class UnifiedThreadOracleTests
{
    [Test]
    [Arguments(ThreadCatalogueItem.Unc, "UNC", 33)]
    [Arguments(ThreadCatalogueItem.Unf, "UNF", 24)]
    [Arguments(ThreadCatalogueItem.Unef, "UNEF", 25)]
    [Arguments(ThreadCatalogueItem.UnConstantPitch, "UN constant pitch", 275)]
    [Arguments(ThreadCatalogueItem.Uns, "UNS special sizes", 130)]
    public async Task Should_match_stored_precision_and_spelling_in_catalogue_order(ThreadCatalogueItem item, string itemName, int count)
    {
        var actual = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").Where(row => row["item"] == itemName).ToArray();
        var rows = CatalogueRows(item).ToArray();
        await Assert.That(actual.Length).IsEqualTo(count);
        await Assert.That(rows.Length).IsEqualTo(actual.Length);
        for (var i = 0; i < rows.Length; i++)
            await rows[i].Check(actual[i]);
    }

    internal static IEnumerable<ThreadOracleRow> CatalogueRows(ThreadCatalogueItem item)
    {
        var itemName = ThreadCatalogue.GetItem(item).Name;
        foreach (var entry in ThreadCatalogue.GetEntries(item))
        {
            if (!UnifiedThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                throw new InvalidDataException(entry.Designation);
            var added = AddedToSpacedSeries(size);
            var constant = size.Series is >= UnifiedThreadSeries.Un4 and <= UnifiedThreadSeries.Un32;
            var pitchPlaces = size.Series switch
            {
                UnifiedThreadSeries.Unc or UnifiedThreadSeries.Unf or UnifiedThreadSeries.Unef when !added => 4,
                UnifiedThreadSeries.Un28 or UnifiedThreadSeries.Un32 => 4,
                UnifiedThreadSeries.Un6 or UnifiedThreadSeries.Un12 when size.Nominal.Inches <= 2 => 4,
                _ => 5,
            };
            var d = Round(size.Nominal.Inches * 25.4, 4);
            var p = Round(25.4 / size.Tpi.Value, pitchPlaces);
            var row = new ThreadOracleRow($"{itemName}|{Designation(size)}");
            row.Add("group", new TextCell("1. Metric and unified fastener threads"));
            row.Add("item", new TextCell(itemName));
            row.Add("designation", new TextCell(Designation(size)));
            row.Add("nominal", new TextCell(size.Nominal.Format(hyphenated: constant || added)));
            row.Add("major_diameter_mm", new NumberCell(d));
            row.Add("pitch_mm", new NumberCell(Round(p, 5)));
            row.Add("tpi", new NumberCell(size.Tpi.Value));
            row.Add("pitch_diameter_mm", new NumberCell(Round(d - .649519 * p, 4)));
            row.Add("minor_diameter_internal_mm", new NumberCell(Round(d - 1.082532 * p, 4)));
            row.Add("root_diameter_external_mm", new NumberCell(Round(d - 1.226869 * p, 4)));
            row.Add("dimensions_from", new TextCell("formula"));
            row.Add("class_limits_in", new TextCell("limits-unified.csv"));
            row.Add("source_family", new TextCell(Family(size.Series)));
            row.Add("series", new TextCell(SeriesId(size.Series)));
            row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
            yield return row;
        }
    }

    [Test]
    public async Task Should_reproduce_each_handbook_class_and_its_evidence()
    {
        var rows = ThreadOracleCsv.Read("solidcore-unified-limits.csv").ToArray();
        await Assert.That(rows.Length).IsEqualTo(2024);
        var index = 0;
        foreach (var series in Enum.GetValues<UnifiedThreadSeries>())
        foreach (var size in UnifiedThreadCatalogue.GetSizes(series).OrderBy(AddedToSpacedSeries)
                     .ThenBy(size => size.Nominal.TenThousandths).ThenBy(size => size.Tpi.Halves))
        foreach (var fit in size.GetAvailableClasses())
        {
            var limits = size.GetClassLimits(fit);
            var inches = limits.Limits;
            await Assert.That(inches.TryConvertInchesToMillimetres(out var mm)).IsTrue();
            var designation = Designation(size);
            var className = UnifiedThreadClasses.GetName(fit);
            var row = new ThreadOracleRow($"{SeriesId(series)}|{designation}|{className}");
            row.Add("family_id", new TextCell(Family(series)));
            row.Add("series", new TextCell(SeriesId(series)));
            row.Add("designation", new TextCell(designation));
            row.Add("class", new TextCell(className));
            row.Add("side", new TextCell(limits.Side == ThreadSide.External ? "external" : "internal"));
            row.Add("allowance_in", ThreadOracleCell.OptionalNumber(limits.Allowance));
            AddLimit("major_max", inches.Major.Maximum, mm.Major.Maximum);
            AddLimit("major_min", inches.Major.Minimum, mm.Major.Minimum);
            AddLimit("pitch_max", inches.Pitch.Maximum, mm.Pitch.Maximum);
            AddLimit("pitch_min", inches.Pitch.Minimum, mm.Pitch.Minimum);
            AddLimit("minor_max", inches.Minor.Maximum, mm.Minor.Maximum);
            AddLimit("minor_min", inches.Minor.Minimum, mm.Minor.Minimum);
            row.Add("length_of_engagement_basis", new TextCell(limits.Engagement.Kind switch
            {
                UnifiedThreadEngagementKind.OneDiameter => "one diameter",
                UnifiedThreadEngagementKind.NinePitches => FormattableString.Invariant($"nine pitches; tolerance based on a diameter of {limits.Engagement.BasisDiameter:g6} in"),
                _ => throw new InvalidDataException("The handbook has no specified engagement row."),
            }));
            row.Add("minor_min_four_places_in", ThreadOracleCell.OptionalNumber(limits.MinorMinimumAtFourPlaces));
            row.Add("minor_max_four_places_in", ThreadOracleCell.OptionalNumber(limits.MinorMaximumAtFourPlaces));
            row.Add("limits_from", new ThreadOracleCell.Provenance(limits.IsHandbookRow ?
                ThreadLimitProvenance.HandbookTable : ThreadLimitProvenance.HandbookConstruction));
            row.Add("note", new ThreadOracleCell.Present(!limits.AdjustedLimits.IsEmpty || limits.Misprint.HasValue));
            await row.Check(rows[index++]);

            void AddLimit(string stem, double? imperial, double? metric)
            {
                row.Add(stem + "_in", ThreadOracleCell.OptionalNumber(imperial));
                row.Add(stem + "_mm", ThreadOracleCell.OptionalNumber(metric));
            }
        }
        await Assert.That(index).IsEqualTo(rows.Length);
    }

    private static bool AddedToSpacedSeries(UnifiedThreadSize size)
    {
        var sixteenths = size.Nominal.Inches * 16;
        return (size.Series, sixteenths, size.Tpi.Value) is (UnifiedThreadSeries.Unef, 19, 18)
            or (UnifiedThreadSeries.Uns, 7 or 8 or 9 or 10 or 12 or 14 or 16, 36 or 40)
            or (UnifiedThreadSeries.Uns, 22, 24);
    }

    private static string Designation(UnifiedThreadSize size) =>
        size.FormatDesignation(hyphenated: size.Series >= UnifiedThreadSeries.Un4 || AddedToSpacedSeries(size));

    private static string Family(UnifiedThreadSeries series) => series is UnifiedThreadSeries.Unc or UnifiedThreadSeries.Unf or UnifiedThreadSeries.Unef
        ? "unified_coarse_fine" : "unified_constant_pitch";

    private static string SeriesId(UnifiedThreadSeries series) => series switch
    {
        UnifiedThreadSeries.Unc => "coarse", UnifiedThreadSeries.Unf => "fine", UnifiedThreadSeries.Unef => "extra_fine",
        UnifiedThreadSeries.Uns => "uns", _ => "un_" + series.ToString()[2..],
    };

    private static double Round(double v, int places) => ThreadNumberRounding.TryRoundToEven(v, places, out var value) ? value :
        throw new InvalidDataException("The published unified dimensions must be finite.");
}
