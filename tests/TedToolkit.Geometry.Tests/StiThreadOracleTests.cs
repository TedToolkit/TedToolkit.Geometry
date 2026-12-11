// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two database views and publication provenance in solidcore/src/threads/sti/oracle.rs.

using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;
using NumberCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Number;

namespace TedToolkit.Geometry.Tests;

internal sealed class StiThreadOracleTests
{
    [Test]
    [Arguments(ThreadCatalogueItem.StiInch, "STI, inch", 52)]
    [Arguments(ThreadCatalogueItem.StiMetric, "STI, metric", 39)]
    public async Task Catalogue_should_match_the_hole_dimensions_and_published_evidence(
        ThreadCatalogueItem item, string itemName, int count)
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
            if (!StiThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                throw new InvalidDataException(entry.Designation);
            var inch = size.Unit == StiThreadUnit.Inch;
            var collected = size.Series is StiThreadSeries.InchCoarse or StiThreadSeries.InchFine;
            var major = inch ? size.GetClassLimits(StiThreadClass.B2).Diameters.Major.Minimum!.Value * 25.4 : size.GetBasicDimensions().MajorDiameter;
            var d = Round(major, 4);
            var p = Round(size.ThreadsPerInch is { } tpi ? 25.4 / tpi : size.Pitch, 5);
            var row = new ThreadOracleRow($"{itemName}|{entry.Designation}");
            row.Add("group", new TextCell("4. Speciality and legacy threads"));
            row.Add("item", new TextCell(itemName));
            row.Add("designation", new TextCell(size.ToString()));
            row.Add("nominal", new TextCell(size.FormatNominal()));
            row.Add("major_diameter_mm", new NumberCell(d));
            row.Add("pitch_mm", new NumberCell(p));
            row.Add("tpi", ThreadOracleCell.OptionalNumber(size.ThreadsPerInch));
            row.Add("pitch_diameter_mm", new NumberCell(Round(d - .649519 * p, 4)));
            row.Add("minor_diameter_internal_mm", new NumberCell(Round(d - 1.082532 * p, 4)));
            row.Add("root_diameter_external_mm", new NumberCell(Round(d - 1.226869 * p, 4)));
            row.Add("tap_drill_from", new TextCell(collected ? "collected" : ""));
            row.Add("dimensions_from", new TextCell("formula"));
            row.Add("class_limits_in", new TextCell(inch ? "limits-sti.csv" : ""));
            row.Add("grade", new TextCell(inch ? "A" : "C"));
            var evidence = collected ? "tapped hole confirmed by the military standard sheet for these inserts (primary source)"
                : inch ? "taken from the military standard sheet for these inserts (primary source)" : "one publisher";
            if (size.IsInactiveForNewDesign)
                evidence += "; the sheet marks this column inactive for new design after 3 March 1969";
            row.Add("evidence", new TextCell(evidence));
            row.Add("publishers", new TextCell(collected ? "amesweb.info; everyspec.com" : inch ? "everyspec.com" : "d23ezng0vx028q.cloudfront.net"));
            row.Add("source_family", new TextCell("thread_inserts"));
            row.Add("series", new TextCell(SeriesId(size.Series)));
            row.FillCatalogue("tap_drill_mm");
            yield return row;
        }
    }

    [Test]
    public async Task Limits_should_match_both_internal_classes_in_the_specification_size_order()
    {
        var actual = ThreadOracleCsv.Read("solidcore-sti-limits.csv").ToArray();
        var sizes = StiThreadCatalogue.Series.SelectMany(series => StiThreadCatalogue.GetSizes(series))
            .Where(size => size.Unit == StiThreadUnit.Inch).OrderBy(size => size.NominalDiameter).ThenBy(size => size.ThreadsPerInch);
        await Assert.That(actual.Length).IsEqualTo(104);
        var i = 0;
        foreach (var size in sizes)
        foreach (var fit in size.GetAvailableClasses())
        {
            var limits = size.GetClassLimits(fit);
            var inches = limits.Diameters;
            await Assert.That(inches.TryConvertInchesToMillimetres(out var mm)).IsTrue();
            var className = fit == StiThreadClass.B2 ? "2B" : "3B";
            var designation = size.ToString();
            var row = new ThreadOracleRow($"{designation}|{className}");
            row.Add("family_id", new TextCell("thread_inserts"));
            row.Add("series", new TextCell(SeriesId(size.Series)));
            row.Add("designation", new TextCell(designation));
            row.Add("class", new TextCell(className));
            row.Add("side", new TextCell("internal"));
            row.Add("allowance_in", new ThreadOracleCell.Empty());
            row.Add("length_of_engagement_basis", new ThreadOracleCell.Empty());
            AddLimit("major_max", inches.Major.Maximum, mm.Major.Maximum);
            AddLimit("major_min", inches.Major.Minimum, mm.Major.Minimum);
            AddLimit("pitch_max", inches.Pitch.Maximum, mm.Pitch.Maximum);
            AddLimit("pitch_min", inches.Pitch.Minimum, mm.Pitch.Minimum);
            AddLimit("minor_max", inches.Minor.Maximum, mm.Minor.Maximum);
            AddLimit("minor_min", inches.Minor.Minimum, mm.Minor.Minimum);
            await row.Check(actual[i++]);

            void AddLimit(string stem, double? value, double? converted)
            {
                row.Add(stem + "_in", ThreadOracleCell.OptionalNumber(value));
                row.Add(stem + "_mm", ThreadOracleCell.OptionalNumber(converted));
            }
        }
        await Assert.That(i).IsEqualTo(actual.Length);
    }

    private static string SeriesId(StiThreadSeries series) => series switch
    {
        StiThreadSeries.InchCoarse => "sti_unified_coarse",
        StiThreadSeries.InchFine => "sti_unified_fine",
        StiThreadSeries.InchOther => "sti_unified_other",
        StiThreadSeries.MetricCoarse => "sti_metric_coarse",
        StiThreadSeries.MetricFine => "sti_metric_fine",
        _ => throw new ArgumentOutOfRangeException(nameof(series)),
    };

    private static double Round(double value, int places) => ThreadNumberRounding.TryRoundToEven(value, places, out var rounded)
        ? rounded : throw new InvalidDataException("The catalogue publishes finite STI dimensions.");
}
