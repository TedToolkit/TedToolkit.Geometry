// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Catalogue projections from threads/{acme,hose,knuckle,pg,square,whitworth}/oracle.rs.

using System.Globalization;
using NumberCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Number;
using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;

namespace TedToolkit.Geometry.Tests;

internal static class ThreadFamilyCatalogueRows
{
    internal static IEnumerable<ThreadOracleRow> Acme(ThreadCatalogueItem item)
    {
        foreach (var entry in ThreadCatalogue.GetEntries(item))
        {
            if (!AcmeThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                throw new InvalidDataException(entry.Designation);
            var stub = size.Series == AcmeThreadSeries.Stub;
            var d = Round(size.Nominal.Inches * 25.4, 4);
            var p = Round(25.4 / size.ThreadsPerInch, 6);
            var row = Row(item, entry.Designation, size.FormatNominal(), "acme", stub ? "stub" : "general_purpose");
            row.Add("major_diameter_mm", new NumberCell(d));
            row.Add("pitch_mm", new NumberCell(Round(p, 5)));
            row.Add("tpi", new NumberCell(size.ThreadsPerInch));
            row.Add("pitch_diameter_mm", new NumberCell(Round(d - (stub ? .3 : .5) * p, 4)));
            row.Add("minor_diameter_mm", new NumberCell(Round(d - (stub ? .6 * p : p), 4)));
            row.Add("dimensions_from", new TextCell("formula"));
            row.Add("class_limits_in", new TextCell("limits-acme.csv"));
            row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
            yield return row;
        }
    }

    internal static IEnumerable<ThreadOracleRow> Whitworth(ThreadCatalogueItem item)
    {
        foreach (var entry in ThreadCatalogue.GetEntries(item))
        {
            if (!WhitworthThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                throw new InvalidDataException(entry.Designation);
            var ba = size.Series == WhitworthThreadSeries.Ba;
            var basic = size.GetBasicDimensions();
            var major = ba ? basic.MajorDiameter : Round(size.ThirtySeconds!.Value / 32d * 25.4, 4);
            var pitch = ba ? basic.Pitch : Round(25.4 / size.ThreadsPerInch!.Value, 6);
            var depth = (ba ? .6 : .640327) * pitch;
            var series = ba ? "ba" : size.Series == WhitworthThreadSeries.Bsw ? "coarse" : "fine";
            var row = Row(item, entry.Designation, ba ? size.Nominal : $"{size.Nominal} in", ba ? "british_association" : "whitworth", series);
            row.Add("major_diameter_mm", new NumberCell(Round(major, 4)));
            row.Add("pitch_mm", new NumberCell(Round(pitch, 5)));
            row.Add("tpi", ThreadOracleCell.OptionalNumber(size.ThreadsPerInch));
            row.Add("pitch_diameter_mm", new NumberCell(Round(major - depth, 4)));
            row.Add("minor_diameter_mm", new NumberCell(Round(major - (ba ? 1.2 * pitch : 2 * depth), 4)));
            row.Add("thread_depth_mm", new NumberCell(Round(depth, 4)));
            row.Add("dimensions_from", new TextCell("formula"));
            if (size.IsInHandbook)
                row.Add("class_limits_in", new TextCell("limits-whitworth.csv"));
            row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
            yield return row;
        }
    }

    internal static IEnumerable<ThreadOracleRow> Hose()
    {
        foreach (var size in HoseThreadCatalogue.GetSizes(HoseThreadSeries.Npsh))
        {
            var b = size.GetBasicDimensions();
            var nominal = size.HoseSize.Inches.ToString("0.####", CultureInfo.InvariantCulture).TrimStart('0');
            var designation = FormattableString.Invariant($"{nominal}-{size.ThreadsPerInch}NPSH");
            var row = Row(ThreadCatalogueItem.Npsh, designation, nominal, "hose", "npsh_straight_hose");
            row.Add("major_diameter_mm", new NumberCell(Round(b.Nipple.Major * 25.4, 4)));
            row.Add("pitch_diameter_mm", new NumberCell(Round(b.Nipple.Pitch * 25.4, 5)));
            row.Add("tpi", new NumberCell(size.ThreadsPerInch));
            row.Add("pitch_mm", new NumberCell(new ThreadFraction(254 * 2, 10 * size.ThreadsPerInchHalves).Round(5).ToCheckedDouble()));
            row.Add("dimensions_from", new TextCell("computed when collected"));
            if (size.HasHandbookLimits)
                row.Add("class_limits_in", new TextCell("limits-hose.csv"));
            row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
            yield return row;
        }
    }

    internal static IEnumerable<ThreadOracleRow> Pg()
    {
        foreach (var size in PgThreadCatalogue.GetSizes())
        {
            var b = size.GetBasicDimensions();
            var nominal = (size.NumberTenths / 10m).ToString("0.#", CultureInfo.InvariantCulture);
            var row = Row(ThreadCatalogueItem.Pg, $"PG {nominal}", nominal, "conduit_glands", "pg");
            var places = b.ThreadsPerInch switch { 20 => 2, 18 => 5, 16 => 3, _ => throw new InvalidDataException(nominal) };
            row.Add("major_diameter_mm", new NumberCell(b.MajorDiameter));
            row.Add("pitch_mm", new NumberCell((double)decimal.Round(25.4m / b.ThreadsPerInch, places, MidpointRounding.AwayFromZero)));
            row.Add("tpi", new NumberCell(b.ThreadsPerInch));
            row.Add("pitch_diameter_mm", new NumberCell(b.PitchDiameter));
            row.Add("minor_diameter_mm", new NumberCell(b.MinorDiameter));
            row.Add("tap_drill_mm", new NumberCell(b.TapDrillDiameter));
            row.Add("tap_drill_from", new TextCell("collected"));
            row.Add("dimensions_from", new TextCell("the publisher's table"));
            row.FillCatalogue();
            yield return row;
        }
    }

    internal static IEnumerable<ThreadOracleRow> Knuckle()
    {
        foreach (var size in KnuckleThreadCatalogue.GetAggregateCatalogueSizes())
        {
            var d = size.DiameterMillimetres;
            var p = Round(size.PitchMillimetres, 4);
            var nominal = FormattableString.Invariant($"{d} x 1/{size.ThreadsPerInch}");
            var row = Row(ThreadCatalogueItem.Knuckle, size.ToString(), nominal, "round_edison",
                size.Series == KnuckleThreadSeries.One ? "din405_series_1" : "din405_series_2");
            row.Add("major_diameter_mm", new NumberCell(Round(d, 4)));
            row.Add("pitch_mm", new NumberCell(Round(p, 5)));
            row.Add("tpi", new NumberCell(size.ThreadsPerInch));
            row.Add("pitch_diameter_mm", new NumberCell(Round(d - .5 * p, 4)));
            row.Add("root_diameter_external_mm", new NumberCell(Round(d - p, 4)));
            row.Add("minor_diameter_internal_mm", new NumberCell(Round(d - .9 * p, 4)));
            row.Add("major_diameter_internal_mm", new NumberCell(Round(d + .1 * p, 4)));
            row.Add("dimensions_from", new TextCell("formula"));
            row.FillCatalogue();
            yield return row;
        }
    }

    internal static IEnumerable<ThreadOracleRow> Square()
    {
        foreach (var size in SquareThreadCatalogue.GetSizes())
        {
            var row = Row(ThreadCatalogueItem.Square, size.ToString(), size.DiameterMillimetres.ToString(CultureInfo.InvariantCulture),
                "power_other", "square");
            row.Add("major_diameter_mm", new NumberCell(size.DiameterMillimetres));
            row.Add("pitch_mm", new NumberCell(size.Pitch.Millimetres));
            row.FillCatalogue();
            yield return row;
        }
    }

    private static ThreadOracleRow Row(ThreadCatalogueItem item, string designation, string nominal, string family, string series)
    {
        var info = ThreadCatalogue.GetItem(item);
        var row = new ThreadOracleRow($"{info.Name}|{designation}");
        row.Add("group", new TextCell(ThreadCatalogue.GetGroupName(info.Group)));
        row.Add("item", new TextCell(info.Name));
        row.Add("designation", new TextCell(designation));
        row.Add("nominal", new TextCell(nominal));
        row.Add("source_family", new TextCell(family));
        row.Add("series", new TextCell(series));
        return row;
    }

    private static double Round(double value, int places) => ThreadNumberRounding.TryRoundToEven(value, places, out var result)
        ? result : throw new InvalidDataException("A published thread dimension must be finite.");
}
