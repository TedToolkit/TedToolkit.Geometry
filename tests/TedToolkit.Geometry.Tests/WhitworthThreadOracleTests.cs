// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the two database files and their distinct precisions in solidcore/src/threads/whitworth/oracle.rs.

using System.Globalization;

namespace TedToolkit.Geometry.Tests;

internal sealed class WhitworthThreadOracleTests
{
    [Test]
    [Arguments(WhitworthThreadSeries.Bsw, ThreadCatalogueItem.WhitworthBsw, "Whitworth BSW", "coarse", 36)]
    [Arguments(WhitworthThreadSeries.Bsf, ThreadCatalogueItem.WhitworthBsf, "Whitworth BSF", "fine", 30)]
    [Arguments(WhitworthThreadSeries.Ba, ThreadCatalogueItem.Ba, "BA", "ba", 26)]
    public async Task Catalogue_should_match_the_pinned_size_order_and_millimetre_precision(
        WhitworthThreadSeries series, ThreadCatalogueItem item, string itemName, string seriesId, int count)
    {
        var rows = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").Where(row => row["item"] == itemName).ToList();
        var listing = ThreadCatalogue.GetEntries(item);
        await Assert.That(rows.Count).IsEqualTo(count);
        await Assert.That(listing.Length).IsEqualTo(count);
        for (var i = 0; i < count; i++)
        {
            var row = rows[i];
            var designation = listing[i].Designation;
            await Assert.That(row["designation"]).IsEqualTo(designation);
            await Assert.That(WhitworthThreadCatalogue.TryParseDesignation(designation, out var size)).IsTrue();
            await Assert.That(size.Series).IsEqualTo(series);
            var isBa = series == WhitworthThreadSeries.Ba;
            var basic = size.GetBasicDimensions();
            var major = isBa ? basic.MajorDiameter : Round(size.ThirtySeconds!.Value / 32d * 25.4, 4);
            var pitch = isBa ? basic.Pitch : Round(25.4 / size.ThreadsPerInch!.Value, 6);
            var depth = (isBa ? .6 : .640327) * pitch;
            await CompareNumber(row, "major_diameter_mm", Round(major, 4));
            await CompareNumber(row, "pitch_mm", Round(pitch, 5));
            await CompareNumber(row, "tpi", size.ThreadsPerInch);
            await CompareNumber(row, "pitch_diameter_mm", Round(major - depth, 4));
            await CompareNumber(row, "minor_diameter_mm", Round(major - (isBa ? 1.2 * pitch : 2 * depth), 4));
            await CompareNumber(row, "thread_depth_mm", Round(depth, 4));
            await Assert.That(row["nominal"]).IsEqualTo(isBa ? size.Nominal : $"{size.Nominal} in");
            await Assert.That(row["group"]).IsEqualTo("4. Speciality and legacy threads");
            await Assert.That(row["dimensions_from"]).IsEqualTo("formula");
            await Assert.That(row["class_limits_in"]).IsEqualTo(size.IsInHandbook ? "limits-whitworth.csv" : string.Empty);
            await Assert.That(row["source_family"]).IsEqualTo(isBa ? "british_association" : "whitworth");
            await Assert.That(row["series"]).IsEqualTo(seriesId);
            foreach (var column in UnpublishedDimensions)
                await Assert.That(row[column]).IsEqualTo(string.Empty).Because($"{designation} {column}");
        }
    }

    [Test]
    public async Task Handbook_should_match_every_class_and_side_in_inches_and_millimetres()
    {
        var rows = ThreadOracleCsv.Read("solidcore-whitworth-limits.csv").ToList();
        await Assert.That(rows.Count).IsEqualTo(328);
        var index = 0;
        foreach (var series in new[] { WhitworthThreadSeries.Bsw, WhitworthThreadSeries.Bsf })
        foreach (var size in WhitworthThreadCatalogue.GetSizes(series))
        foreach (var fit in size.AvailableFits)
        foreach (var side in new[] { ThreadSide.External, ThreadSide.Internal })
        {
            var row = rows[index++];
            var limits = size.GetClassLimits(fit, side);
            var diameters = limits.Diameters;
            await Assert.That(diameters.TryConvertInchesToMillimetres(out var millimetres)).IsTrue();
            await Assert.That(row["designation"]).IsEqualTo(size.ToString());
            await Assert.That(row["family_id"]).IsEqualTo("whitworth");
            await Assert.That(row["series"]).IsEqualTo(series == WhitworthThreadSeries.Bsw ? "coarse" : "fine");
            await Assert.That(row["class"]).IsEqualTo(WhitworthThreadGeometry.GetFitName(fit));
            await Assert.That(row["side"]).IsEqualTo(side == ThreadSide.External ? "external" : "internal");
            await Assert.That(row["length_of_engagement_basis"]).IsEqualTo("one diameter");
            await Assert.That(row["note"]).IsEqualTo(HandbookNote(limits));
            await CompareNumber(row, "allowance_in", limits.Allowance);
            await CompareLimit(row, "major_max", diameters.Major.Maximum, millimetres.Major.Maximum);
            await CompareLimit(row, "major_min", diameters.Major.Minimum, millimetres.Major.Minimum);
            await CompareLimit(row, "pitch_max", diameters.Pitch.Maximum, millimetres.Pitch.Maximum);
            await CompareLimit(row, "pitch_min", diameters.Pitch.Minimum, millimetres.Pitch.Minimum);
            await CompareLimit(row, "minor_max", diameters.Minor.Maximum, millimetres.Minor.Maximum);
            await CompareLimit(row, "minor_min", diameters.Minor.Minimum, millimetres.Minor.Minimum);
        }
        await Assert.That(index).IsEqualTo(rows.Count);
    }

    private static readonly string[] UnpublishedDimensions =
    [
        "minor_diameter_internal_mm", "root_diameter_external_mm", "major_diameter_internal_mm", "crest_clearance_mm",
        "root_radius_external_min_mm", "root_radius_external_max_mm", "pitch_diameter_at_small_end_E0_mm",
        "effective_thread_length_L2_mm", "thread_height_mm",
    ];

    private static string HandbookNote(WhitworthThreadClassLimits limits)
    {
        var note = limits.Side == ThreadSide.External
            ? "minor_max is the British basic minor diameter, which the handbook gives as the largest minor diameter of the screw; the limits of the major diameter of the British form are not in the handbook, which tabulates the American truncated form"
            : "major_min is the basic major diameter; minor_max is the largest minor diameter of the nut, which the handbook set to agree with BS 84-1940; the smallest is given there for the American truncated form only";
        if (limits.Fit == WhitworthThreadFit.Loose)
            note += "; class 1 (loose) is an American class with an allowance: the handbook says it has no British equivalent";
        if (limits.Correction is { } correction)
            note += FormattableString.Invariant($"; the handbook's table prints {correction.PrintedMaximumPitchDiameter} for the largest pitch diameter of this class, a misprint: the basic pitch diameter less the allowance is {correction.CorrectedMaximumPitchDiameter}, which is kept");
        return note;
    }

    private static async Task CompareLimit(Dictionary<string, string> row, string name, double? inches, double? millimetres)
    {
        await CompareNumber(row, name + "_in", inches);
        await CompareNumber(row, name + "_mm", millimetres);
    }

    private static async Task CompareNumber(Dictionary<string, string> row, string column, double? expected)
    {
        if (expected is { } value)
        {
            var actual = double.Parse(row[column], CultureInfo.InvariantCulture);
            await Assert.That(BitConverter.DoubleToInt64Bits(actual)).IsEqualTo(BitConverter.DoubleToInt64Bits(value))
                .Because($"{row["designation"]} {column}: {actual:R} versus {value:R}");
        }
        else
        {
            await Assert.That(row[column]).IsEqualTo(string.Empty).Because($"{row["designation"]} {column}");
        }
    }

    private static double Round(double value, int places) => ThreadNumberRounding.TryRoundToEven(value, places, out var rounded)
        ? rounded : throw new InvalidOperationException("The database publishes finite catalogue dimensions.");
}
