// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the database series order and ISO tolerance evidence in solidcore/src/threads/metric/oracle.rs.

using System.Globalization;
using NumberCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Number;
using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;

namespace TedToolkit.Geometry.Tests;

internal sealed class MetricThreadOracleTests
{
    [Test]
    [Arguments(ThreadCatalogueItem.IsoMetricCoarse, "ISO metric coarse (M)", 40)]
    [Arguments(ThreadCatalogueItem.IsoMetricFine, "ISO metric fine (M)", 312)]
    [Arguments(ThreadCatalogueItem.Mj, "MJ", 79)]
    public async Task Catalogue_should_match_the_order_designations_and_profile_specific_diameters(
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
            if (!MetricThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                throw new InvalidDataException(entry.Designation);
            var dims = size.GetBasicDimensions();
            var row = new ThreadOracleRow($"{itemName}|{Designation(size)}");
            row.Add("group", new TextCell("1. Metric and unified fastener threads"));
            row.Add("item", new TextCell(itemName));
            row.Add("designation", new TextCell(Designation(size)));
            row.Add("nominal", new TextCell(Nominal(size)));
            row.Add("major_diameter_mm", new NumberCell(dims.MajorDiameter));
            row.Add("pitch_mm", new NumberCell(dims.Pitch));
            row.Add("pitch_diameter_mm", new NumberCell(Round(dims.PitchDiameter)));
            row.Add("minor_diameter_internal_mm", new NumberCell(Round(dims.InternalMinorDiameter)));
            row.Add("root_diameter_external_mm", new NumberCell(Round(dims.ExternalMinorDiameter)));
            var radii = dims.ExternalRootRadii;
            row.Add("root_radius_external_min_mm", ThreadOracleCell.OptionalNumber(radii is { } rmin ? Round(rmin.Minimum) : null));
            row.Add("root_radius_external_max_mm", ThreadOracleCell.OptionalNumber(radii is { } rmax ? Round(rmax.Maximum) : null));
            row.Add("dimensions_from", new TextCell("formula"));
            row.Add("class_limits_in", new TextCell("limits-metric.csv"));
            row.Add("source_family", new TextCell(Family(size)));
            row.Add("series", new TextCell(Series(size.Series)));
            row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
            yield return row;
        }
    }

    [Test]
    public async Task Limits_should_follow_the_published_class_order_and_record_the_basis_of_each_tolerance()
    {
        using var actual = ThreadOracleCsv.Read("solidcore-metric-limits.csv").GetEnumerator();
        var count = 0;
        foreach (var size in LimitsOrder())
        {
            var available = size.GetAvailableClasses();
            var fits = size.Form == MetricThreadForm.Mj ? available.AsEnumerable()
                : available.OrderBy(fit => ClassOrder[fit.ToString()]);
            foreach (var fit in fits)
            {
                var limit = size.GetClassLimits(fit);
                var dims = limit.Diameters;
                var row = new ThreadOracleRow($"{Family(size)}|{Series(size.Series)}|{Designation(size)}|{fit}");
                row.Add("family_id", new TextCell(Family(size)));
                row.Add("series", new TextCell(Series(size.Series)));
                row.Add("designation", new TextCell(Designation(size)));
                row.Add("class", new TextCell(fit.ToString()));
                row.Add("side", new TextCell(fit.Side == ThreadSide.External ? "external" : "internal"));
                row.Add("deviation_um", new NumberCell(limit.DeviationMicrometres));
                row.Add("major_max_mm", ThreadOracleCell.OptionalNumber(dims.Major.Maximum));
                row.Add("major_min_mm", ThreadOracleCell.OptionalNumber(dims.Major.Minimum));
                row.Add("pitch_max_mm", ThreadOracleCell.OptionalNumber(dims.Pitch.Maximum));
                row.Add("pitch_min_mm", ThreadOracleCell.OptionalNumber(dims.Pitch.Minimum));
                row.Add("minor_max_mm", ThreadOracleCell.OptionalNumber(dims.Minor.Maximum));
                row.Add("minor_min_mm", ThreadOracleCell.OptionalNumber(dims.Minor.Minimum));
                row.Add("tolerances_from", new ThreadOracleCell.Provenance(limit.Standing switch
                {
                    IsoMetricThreadToleranceStanding.Standard => ThreadLimitProvenance.Standard,
                    IsoMetricThreadToleranceStanding.TwoPublishers => ThreadLimitProvenance.TwoPublishers,
                    IsoMetricThreadToleranceStanding.ReferencePage => ThreadLimitProvenance.ReferencePage,
                    _ => throw new InvalidDataException("Every size in the ISO tables must have a tolerance source."),
                }));
                row.Add("note", new TextCell(Note(size, limit)));
                await Assert.That(actual.MoveNext()).IsTrue().Because(row.Key);
                await row.Check(actual.Current);
                count++;
            }
        }
        await Assert.That(actual.MoveNext()).IsFalse();
        await Assert.That(count).IsEqualTo(9298);
    }

    private static IEnumerable<MetricThreadSize> LimitsOrder()
    {
        var mj = MetricThreadCatalogue.GetSizes(MetricThreadSeries.MjFastener);
        var gathered = mj.Where(t => t.DiameterHundredths <= 3900).GroupBy(t => t.DiameterHundredths)
            .Select(group => group.MinBy(t => t.PitchHundredths)).ToArray();
        var coarse = MetricThreadCatalogue.GetSizes(MetricThreadSeries.Coarse);
        var fine = MetricThreadCatalogue.GetSizes(MetricThreadSeries.Fine)
            .OrderBy(t => t.DiameterHundredths).ThenBy(t => t.PitchHundredths);
        return gathered.Concat(mj.Except(gathered)).Concat(MetricThreadCatalogue.GetSizes(MetricThreadSeries.MjScrew))
            .Concat(coarse.Where(t => t.DiameterHundredths >= 6800)).Concat(fine.Where(t => t.DiameterHundredths >= 6800).OrderBy(t => !LargeCollected(t)))
            .Concat(coarse.Where(t => t.DiameterHundredths < 6800)).Concat(fine.Where(t => t.DiameterHundredths < 6800)
                .OrderBy(t => (t.DiameterHundredths, t.PitchHundredths) is (2600 or 3800, 150)));
    }

    private static bool LargeCollected(MetricThreadSize t) => t.DiameterHundredths <= 10000 && t.DiameterHundredths is not (7800 or 8200) ||
        (t.DiameterHundredths, t.PitchHundredths) is (10500 or 11000 or 12000 or 13000 or 14000 or 15000, 200)
        or (16000 or 17000 or 18000 or 19000 or 20000, 300);

    private static string Note(MetricThreadSize size, MetricThreadClassLimits limit)
    {
        if (size.Form == MetricThreadForm.Mj)
            return "MJ profile: minor diameters are those of the rounded root";
        if (limit.Correction.HasValue)
            return "the pitch diameter tolerance is an evident misprint on the reference page, corrected by the step between grades (not from a primary source)";
        var grade = limit.ToleranceClass.PitchGrade;
        var cell = Cell(grade);
        foreach (var near in new[] { grade - 1, grade + 1 })
        {
            var neighbour = Cell(near);
            if (!Off(cell, neighbour))
                continue;
            var mine = Cell(2 * grade - near);
            var theirs = Cell(2 * near - grade);
            if (!mine.HasValue || Off(cell, mine) || theirs.HasValue && !Off(neighbour, theirs))
                return "the pitch diameter tolerance breaks the step between grades on the reference page (probable misprint)";
        }
        return string.Empty;

        double? Cell(int g) => IsoMetricThreadTolerance.GetTabulatedPitchTolerance(size.MajorDiameter, size.Pitch,
            limit.ToleranceClass.Side, g)?.ToleranceMicrometres;
        static bool Off(double? a, double? b) => a is { } x && b is { } y && x != 0 && y != 0 &&
            Math.Max(x, y) / Math.Min(x, y) is < 1.22 or > 1.32;
    }

    private static readonly Dictionary<string, int> ClassOrder =
        "4H 5H 6H 7H 8H 5G 6G 7G 8G 3h4h 4h 5h4h 5h6h 6h 7h6h 4g 5g4g 5g6g 6g 7g6g 8g 9g8g 6f 6e 7e6e 8e 9e8e"
            .Split(' ').Select((name, i) => (name, i)).ToDictionary(x => x.name, x => x.i, StringComparer.Ordinal);

    private static string Family(MetricThreadSize size) => size.Form == MetricThreadForm.Mj ? "controlled_root"
        : size.DiameterHundredths >= 6800 ? "iso_metric_large" : "iso_metric_small";
    private static string Series(MetricThreadSeries s) => s switch
    {
        MetricThreadSeries.Coarse => "coarse", MetricThreadSeries.Fine => "fine", MetricThreadSeries.MjFastener => "mj",
        MetricThreadSeries.MjScrew => "mj_screw", _ => throw new ArgumentOutOfRangeException(nameof(s)),
    };
    private static string Nominal(MetricThreadSize size) => size.Form == MetricThreadForm.Mj
        ? DecimalComma(size.MajorDiameter) : size.MajorDiameter.ToString("0.##", CultureInfo.InvariantCulture);
    private static string Designation(MetricThreadSize size) => size.Form == MetricThreadForm.Mj
        ? $"MJ{Nominal(size)} x {DecimalComma(size.Pitch)}" : size.ToString();
    private static string DecimalComma(double d) => d.ToString("0.##", CultureInfo.InvariantCulture).Replace('.', ',');
    private static double Round(double d) => ThreadNumberRounding.TryRoundToEven(d, 4, out var result) ? result :
        throw new InvalidDataException("The published metric dimensions are finite.");
}
