// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the two database views in solidcore/src/threads/hose/oracle.rs.

using System.Globalization;

namespace TedToolkit.Geometry.Tests;

internal sealed class HoseThreadOracleTests
{
    [Test]
    public async Task Should_reproduce_the_NPSH_catalogue_in_nominal_order()
    {
        var rows = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").Where(row => row["item"] == "NPSH").ToArray();
        var sizes = HoseThreadCatalogue.GetSizes(HoseThreadSeries.Npsh);
        var listing = ThreadCatalogue.GetEntries(ThreadCatalogueItem.Npsh);
        await Assert.That(rows.Length).IsEqualTo(10);
        await Assert.That(sizes.Length).IsEqualTo(rows.Length);
        await Assert.That(listing.Length).IsEqualTo(rows.Length);
        for (var i = 0; i < rows.Length; i++)
        {
            var row = rows[i];
            var size = sizes[i];
            var basic = size.GetBasicDimensions();
            await Assert.That(row["designation"]).IsEqualTo(Designation(size));
            await Assert.That(HoseThreadCatalogue.TryParseDesignation(row["designation"], out var parsed) && parsed == size).IsTrue();
            await Assert.That(listing[i].Designation).IsEqualTo(size.ToString());
            await Assert.That(row["nominal"]).IsEqualTo(DecimalNominal(size));
            await Assert.That(row["group"]).IsEqualTo("2. Pipe and sealing threads");
            await Assert.That(row["source_family"]).IsEqualTo("hose");
            await Assert.That(row["series"]).IsEqualTo("npsh_straight_hose");
            await Assert.That(row["dimensions_from"]).IsEqualTo("computed when collected");
            await Assert.That(row["class_limits_in"]).IsEqualTo(size.HasHandbookLimits ? "limits-hose.csv" : string.Empty);
            await CheckNumber(row, "major_diameter_mm", Round(basic.Nipple.Major * 25.4, 4));
            await CheckNumber(row, "pitch_diameter_mm", Round(basic.Nipple.Pitch * 25.4, 5));
            await CheckNumber(row, "pitch_mm", new ThreadFraction(254 * 2, 10 * size.ThreadsPerInchHalves).Round(5).ToCheckedDouble());
            await CheckNumber(row, "tpi", size.ThreadsPerInch);
            foreach (var column in new[] { "minor_diameter_internal_mm", "root_diameter_external_mm", "minor_diameter_mm",
                         "major_diameter_internal_mm", "thread_depth_mm", "crest_clearance_mm", "root_radius_external_min_mm",
                         "root_radius_external_max_mm", "pitch_diameter_at_small_end_E0_mm", "effective_thread_length_L2_mm",
                         "thread_height_mm" })
                await Assert.That(row[column]).IsEqualTo(string.Empty).Because($"{row["designation"]} {column}");
        }
    }

    [Test]
    public async Task Should_reproduce_the_handbook_nipple_and_coupling_limits_in_table_order()
    {
        var rows = ThreadOracleCsv.Read("solidcore-hose-limits.csv").ToArray();
        var nh = HoseThreadCatalogue.GetSizes(HoseThreadSeries.Nh)
            .Where(size => size.Service != HoseThreadService.GardenHose || size.HoseSize.Sixteenths == 12).ToArray();
        var npsh = HoseThreadCatalogue.GetSizes(HoseThreadSeries.Npsh).Where(size => size.HasHandbookLimits);
        var special = HoseThreadCatalogue.GetSizes(HoseThreadSeries.NhSpecial);
        var sizes = nh.Where(size => size.HoseSize.Sixteenths <= 24).Concat(npsh)
            .Concat(nh.Where(size => size.HoseSize.Sixteenths is > 24 and < 64))
            .Concat(special).Concat(nh.Where(size => size.HoseSize.Sixteenths >= 64));
        await Assert.That(rows.Length).IsEqualTo(36);
        var index = 0;
        foreach (var size in sizes)
        foreach (var side in new[] { ThreadSide.External, ThreadSide.Internal })
        {
            var row = rows[index++];
            var limits = size.GetClassLimits(side);
            var dims = limits.Diameters;
            await Assert.That(row["designation"]).IsEqualTo(Designation(size));
            await Assert.That(HoseThreadCatalogue.TryParseDesignation(row["designation"], out var parsed) && parsed == size).IsTrue();
            await Assert.That(row["side"]).IsEqualTo(side == ThreadSide.External ? "external" : "internal");
            await Assert.That(row["family_id"]).IsEqualTo("hose");
            await Assert.That(row["series"]).IsEqualTo(size.Series switch
            {
                HoseThreadSeries.Npsh => "npsh_straight_hose",
                HoseThreadSeries.NhSpecial => "other_nh",
                _ when size.Service == HoseThreadService.GardenHose => "garden_hose_nh",
                _ => "nh_nst_fire_hose",
            });
            await Assert.That(row["class"]).IsEqualTo(string.Empty);
            await Assert.That(row["length_of_engagement_basis"]).IsEqualTo(string.Empty);
            await Assert.That(row["note"]).IsEqualTo("the first figure of the designation is the hose size, not a diameter of the thread");
            await Assert.That(row["hose_sizes"]).IsEqualTo(HoseSizesText(size));
            await CheckNumber(row, "allowance_in", side == ThreadSide.External ? limits.Allowance : null);
            await CheckLimit("major_max", dims.Major.Maximum);
            await CheckLimit("major_min", dims.Major.Minimum);
            await CheckLimit("pitch_max", dims.Pitch.Maximum);
            await CheckLimit("pitch_min", dims.Pitch.Minimum);
            await CheckLimit("minor_max", dims.Minor.Maximum);
            await CheckLimit("minor_min", dims.Minor.Minimum);

            async Task CheckLimit(string stem, double? value)
            {
                await CheckNumber(row, stem + "_in", value);
                await CheckNumber(row, stem + "_mm", value is { } inches ? Round(inches * 25.4, 4) : null);
            }
        }
        await Assert.That(index).IsEqualTo(rows.Length);
    }

    private static string DecimalNominal(HoseThreadSize size) =>
        size.HoseSize.Inches.ToString("0.####", CultureInfo.InvariantCulture).TrimStart('0');

    private static string Designation(HoseThreadSize size)
    {
        var symbol = size.Series == HoseThreadSeries.NhSpecial ? "NH (SPL)" :
            size.Service == HoseThreadService.ChemicalEngineAndBoosterHose ? "NST" : HoseThreadCatalogue.GetSymbol(size.Series);
        return FormattableString.Invariant($"{DecimalNominal(size)}-{size.ThreadsPerInch}{symbol}");
    }

    private static string HoseSizesText(HoseThreadSize size)
    {
        var table = HoseThreadCatalogue.GetTableRow(size)!.Value;
        var sizes = string.Join(", ", table.HoseSizes.Select(n => new HoseNominalSize(n)));
        return sizes + (size.Service switch
        {
            HoseThreadService.GardenHose => " (garden hose)",
            HoseThreadService.ChemicalEngineAndBoosterHose => " (chemical engine and booster hose)",
            HoseThreadService.FireHose when size.Series == HoseThreadSeries.NhSpecial => " (fire hose, the Navy's special thread)",
            HoseThreadService.FireHose => " (fire hose)",
            _ => string.Empty,
        });
    }

    private static double Round(double value, int places) => ThreadNumberRounding.TryRoundToEven(value, places, out var rounded)
        ? rounded : throw new InvalidDataException("The pinned hose dimensions must be finite.");

    private static async Task CheckNumber(Dictionary<string, string> row, string column, double? expected)
    {
        if (expected is { } number)
        {
            var actual = double.Parse(row[column], CultureInfo.InvariantCulture);
            await Assert.That(BitConverter.DoubleToInt64Bits(actual)).IsEqualTo(BitConverter.DoubleToInt64Bits(number))
                .Because($"{row["designation"]} {column} expected {number:R}, found {actual:R}");
        }
        else
            await Assert.That(row[column]).IsEqualTo(string.Empty).Because($"{row["designation"]} {column}");
    }
}
