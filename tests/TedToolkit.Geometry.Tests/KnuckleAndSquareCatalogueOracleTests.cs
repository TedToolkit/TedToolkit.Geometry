// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the database rows in solidcore/src/threads/{knuckle,square}/oracle.rs.

using System.Globalization;
using Microsoft.VisualBasic.FileIO;

namespace TedToolkit.Geometry.Tests;

internal sealed class KnuckleAndSquareCatalogueOracleTests
{
    private static readonly string[] CommonUnpublishedColumns =
    [
        "minor_diameter_mm", "thread_depth_mm", "crest_clearance_mm", "root_radius_external_min_mm",
        "root_radius_external_max_mm", "pitch_diameter_at_small_end_E0_mm", "effective_thread_length_L2_mm",
        "thread_height_mm", "tap_drill_mm", "tap_drill_from", "tap_drills_in", "class_limits_in",
    ];

    [Test]
    public async Task Should_match_the_stored_knuckle_dimensions_and_aggregate_exclusions()
    {
        var rows = ReadCatalogue("Knuckle (Rd, DIN 405)");
        var sizes = KnuckleThreadCatalogue.GetAggregateCatalogueSizes();
        var listing = ThreadCatalogue.GetEntries(ThreadCatalogueItem.Knuckle);
        await Assert.That(rows.Count).IsEqualTo(62);
        await Assert.That(sizes.Length).IsEqualTo(rows.Count);
        await Assert.That(listing.Length).IsEqualTo(rows.Count);
        await Assert.That(KnuckleThreadCatalogue.GetSizes().Where(size => !size.IsInAggregateCatalogue)
            .Select(size => (int)size.DiameterMillimetres).SequenceEqual([14, 135])).IsTrue();
        for (var i = 0; i < sizes.Length; i++)
        {
            var size = sizes[i];
            var row = rows[i];
            var d = (double)size.DiameterMillimetres;
            var p = Round(size.PitchMillimetres, 4);
            var designation = row["designation"];
            await Assert.That(designation).IsEqualTo(listing[i].Designation);
            await Assert.That(KnuckleThreadCatalogue.TryParseDesignation(designation, out var parsed) && parsed == size).IsTrue();
            await Assert.That(row["nominal"]).IsEqualTo(FormattableString.Invariant($"{size.DiameterMillimetres} x 1/{size.ThreadsPerInch}"));
            await Assert.That(Round(d, 4)).IsEqualTo(Number(row, "major_diameter_mm"));
            await Assert.That(Round(p, 5)).IsEqualTo(Number(row, "pitch_mm"));
            await Assert.That((double)size.ThreadsPerInch).IsEqualTo(Number(row, "tpi"));
            await Assert.That(Round(d - .5 * p, 4)).IsEqualTo(Number(row, "pitch_diameter_mm"));
            await Assert.That(Round(d - p, 4)).IsEqualTo(Number(row, "root_diameter_external_mm"));
            await Assert.That(Round(d - .9 * p, 4)).IsEqualTo(Number(row, "minor_diameter_internal_mm"));
            await Assert.That(Round(d + .1 * p, 4)).IsEqualTo(Number(row, "major_diameter_internal_mm"));
            await Assert.That(row["dimensions_from"]).IsEqualTo("formula");
            await Assert.That(row["group"]).IsEqualTo("4. Speciality and legacy threads");
            await Assert.That(row["source_family"]).IsEqualTo("round_edison");
            await Assert.That(row["series"]).IsEqualTo(size.Series == KnuckleThreadSeries.One ? "din405_series_1" : "din405_series_2");
            await CheckEmptyCells(row, CommonUnpublishedColumns);
        }
    }

    [Test]
    public async Task Should_match_square_order_major_and_pitch_with_the_unpublished_cells_empty()
    {
        var rows = ReadCatalogue("Square");
        var sizes = SquareThreadCatalogue.GetSizes();
        var listing = ThreadCatalogue.GetEntries(ThreadCatalogueItem.Square);
        await Assert.That(rows.Count).IsEqualTo(22);
        await Assert.That(sizes.Length).IsEqualTo(rows.Count);
        await Assert.That(listing.Length).IsEqualTo(rows.Count);
        for (var i = 0; i < sizes.Length; i++)
        {
            var row = rows[i];
            var size = sizes[i];
            var designation = row["designation"];
            await Assert.That(designation).IsEqualTo(listing[i].Designation);
            await Assert.That(SquareThreadCatalogue.TryParseDesignation(designation, out var parsed) && parsed == size).IsTrue();
            await Assert.That(row["nominal"]).IsEqualTo(size.DiameterMillimetres.ToString(CultureInfo.InvariantCulture));
            await Assert.That(listing[i].MajorDiameterMillimetres).IsEqualTo(Number(row, "major_diameter_mm"));
            await Assert.That(listing[i].PitchMillimetres).IsEqualTo(Number(row, "pitch_mm"));
            await Assert.That(row["group"]).IsEqualTo("3. Power transmission and motion threads");
            await Assert.That(row["source_family"]).IsEqualTo("power_other");
            await Assert.That(row["series"]).IsEqualTo("square");
            await CheckEmptyCells(row, CommonUnpublishedColumns);
            await CheckEmptyCells(row, ["tpi", "dimensions_from", "pitch_diameter_mm", "minor_diameter_internal_mm",
                "root_diameter_external_mm", "major_diameter_internal_mm"]);
        }
    }

    private static async Task CheckEmptyCells(Dictionary<string, string> row, string[] columns)
    {
        foreach (var column in columns)
            await Assert.That(row[column]).IsEqualTo(string.Empty).Because($"{row["designation"]} {column}");
    }

    private static List<Dictionary<string, string>> ReadCatalogue(string item)
    {
        using var parser = new TextFieldParser(Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-thread-catalogue.csv"));
        parser.SetDelimiters(",");
        var columns = parser.ReadFields() ?? throw new InvalidOperationException("The pinned catalogue must have a header.");
        var itemIndex = Array.IndexOf(columns, "item");
        var rows = new List<Dictionary<string, string>>();
        while (!parser.EndOfData)
        {
            var row = parser.ReadFields() ?? throw new InvalidOperationException("An incomplete catalogue row cannot be compared.");
            if (row[itemIndex] == item)
                rows.Add(columns.Zip(row).ToDictionary(pair => pair.First, pair => pair.Second));
        }
        return rows;
    }

    private static double Number(Dictionary<string, string> row, string column) => double.Parse(row[column], CultureInfo.InvariantCulture);

    private static double Round(double value, int places) =>
        ThreadNumberRounding.TryRoundToEven(value, places, out var rounded) ? rounded :
            throw new InvalidOperationException("The pinned catalogue dimensions have finite representable precision.");
}
