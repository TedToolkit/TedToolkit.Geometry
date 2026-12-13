// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays collected and specification-added UNJ sizes in solidcore/src/threads/unj/oracle.rs.

using NumberCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Number;
using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;

namespace TedToolkit.Geometry.Tests;

internal sealed class UnjThreadOracleTests
{
    [Test]
    public async Task Catalogue_should_use_each_collection_precision_for_the_controlled_root()
    {
        var actual = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").Where(row => row["item"] == "UNJ").ToArray();
        var rows = CatalogueRows().ToArray();
        await Assert.That(actual.Length).IsEqualTo(221);
        await Assert.That(rows.Length).IsEqualTo(actual.Length);
        for (var i = 0; i < rows.Length; i++)
            await rows[i].Check(actual[i]);
    }

    internal static IEnumerable<ThreadOracleRow> CatalogueRows()
    {
        foreach (var entry in ThreadCatalogue.GetEntries(ThreadCatalogueItem.Unj))
        {
            if (!UnjThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                throw new InvalidDataException(entry.Designation);
            var d = Round(size.Nominal.Inches * 25.4, 4);
            var p = Round(25.4 / size.Tpi.Value, Collected(size) ? 4 : 5);
            var designation = Designation(size);
            var row = new ThreadOracleRow($"UNJ|{designation}");
            row.Add("group", new TextCell("1. Metric and unified fastener threads"));
            row.Add("item", new TextCell("UNJ"));
            row.Add("designation", new TextCell(designation));
            row.Add("nominal", new TextCell(size.Nominal.Format(hyphenated: true)));
            row.Add("major_diameter_mm", new NumberCell(d));
            row.Add("pitch_mm", new NumberCell(Round(p, 5)));
            row.Add("tpi", new NumberCell(size.Tpi.Value));
            row.Add("pitch_diameter_mm", new NumberCell(Round(d - .649519 * p, 4)));
            row.Add("minor_diameter_internal_mm", new NumberCell(Round(d - .974279 * p, 4)));
            row.Add("root_diameter_external_mm", new NumberCell(Round(d - 1.154701 * p, 4)));
            row.Add("root_radius_external_min_mm", new NumberCell(Round(.15011 * p, 4)));
            row.Add("root_radius_external_max_mm", new NumberCell(Round(.18042 * p, 4)));
            row.Add("dimensions_from", new TextCell("formula"));
            row.Add("class_limits_in", new TextCell("limits-unj.csv"));
            row.Add("source_family", new TextCell("controlled_root"));
            row.Add("series", new TextCell(SeriesId(size.Series)));
            row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
            yield return row;
        }
    }

    [Test]
    public async Task Limits_should_preserve_each_series_order_engagement_and_root_radius_interval()
    {
        var actual = ThreadOracleCsv.Read("solidcore-unj-limits.csv").ToArray();
        await Assert.That(actual.Length).IsEqualTo(442);
        var i = 0;
        foreach (var series in UnjThreadCatalogue.Series)
        foreach (var size in UnjThreadCatalogue.GetSizes(series).OrderBy(s => !Collected(s))
                     .ThenBy(s => s.Nominal.TenThousandths).ThenBy(s => s.Tpi.Value))
        foreach (var fit in new[] { UnjThreadClass.A3, UnjThreadClass.B3 })
        {
            var limits = size.GetClassLimits(fit);
            var inches = limits.Limits;
            await Assert.That(inches.TryConvertInchesToMillimetres(out var mm)).IsTrue();
            var className = fit == UnjThreadClass.A3 ? "3A" : "3B";
            var designation = Designation(size);
            var row = new ThreadOracleRow($"{SeriesId(series)}|{designation}|{className}");
            row.Add("family_id", new TextCell("controlled_root"));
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
            var min = limits.ExternalRootRadii?.Minimum;
            var max = limits.ExternalRootRadii?.Maximum;
            AddLimit("root_radius_min", min, min is { } lo ? Round(lo * 25.4, 4) : null);
            AddLimit("root_radius_max", max, max is { } hi ? Round(hi * 25.4, 4) : null);
            row.Add("length_of_engagement_basis", new TextCell(limits.Engagement.Kind switch
            {
                UnifiedThreadEngagementKind.OneDiameter => "one diameter",
                UnifiedThreadEngagementKind.NinePitches => FormattableString.Invariant($"nine pitches; tolerance based on a diameter of {limits.Engagement.BasisDiameter:g6} in"),
                _ => throw new InvalidDataException("The published UNJ classes require a specification engagement basis."),
            }));
            row.Add("limits_from", new ThreadOracleCell.Provenance(limits.IsSpecificationRow ?
                ThreadLimitProvenance.SpecificationTable : ThreadLimitProvenance.SpecificationConstruction));
            row.Add("note", new ThreadOracleCell.Present(!limits.RetainedValues.IsEmpty || !limits.Misprints.IsEmpty));
            await row.Check(actual[i++]);

            void AddLimit(string stem, double? value, double? converted)
            {
                row.Add(stem + "_in", ThreadOracleCell.OptionalNumber(value));
                row.Add(stem + "_mm", ThreadOracleCell.OptionalNumber(converted));
            }
        }
        await Assert.That(i).IsEqualTo(actual.Length);
    }

    private static bool Collected(UnjThreadSize size) => size.Nominal.Number is null &&
        (size.Series == UnjThreadSeries.Unjf || size.Series == UnjThreadSeries.Unjc && size.Nominal.TenThousandths <= 10000);

    private static string Designation(UnjThreadSize size) => FormattableString.Invariant(
        $"{size.Nominal.Format(hyphenated: true)}-{size.Tpi.Value:g6} {UnjThreadCatalogue.GetDesignationSymbol(size.Series)}");

    private static string SeriesId(UnjThreadSeries series) => series switch
    {
        UnjThreadSeries.Unjc => "unjc", UnjThreadSeries.Unjf => "unjf", UnjThreadSeries.Unjef => "unjef",
        UnjThreadSeries.Unj8 => "unj_8", UnjThreadSeries.Unj12 => "unj_12", UnjThreadSeries.Unj16 => "unj_16",
        _ => throw new ArgumentOutOfRangeException(nameof(series)),
    };

    private static double Round(double value, int places) => ThreadNumberRounding.TryRoundToEven(value, places, out var rounded)
        ? rounded : throw new InvalidDataException("The published UNJ dimensions are finite.");
}
