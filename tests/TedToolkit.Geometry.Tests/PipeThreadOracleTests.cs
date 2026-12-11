// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the ISO and American pipe catalogue and limits in solidcore/src/threads/pipe/oracle.rs.

using System.Globalization;
using NumberCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Number;
using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;
using Us = TedToolkit.Geometry.AmericanPipeThreadSeries;
using Iso = TedToolkit.Geometry.IsoPipeThreadSeries;

namespace TedToolkit.Geometry.Tests;

internal sealed class PipeThreadOracleTests
{
    private static readonly ThreadCatalogueItem[] PipeItems =
    [
        ThreadCatalogueItem.Npt, ThreadCatalogueItem.Nptf, ThreadCatalogueItem.Npsm, ThreadCatalogueItem.Npsl,
        ThreadCatalogueItem.BsppG, ThreadCatalogueItem.BsptR,
    ];

    [Test]
    public async Task Catalogue_should_replay_the_six_pipe_series_at_their_stored_pitch_precision()
    {
        var expected = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv")
            .Where(row => PipeItems.Any(item => ThreadCatalogue.GetItem(item).Name == row["item"]));
        await CheckRows(CatalogueRows(), expected, 108);
    }

    internal static IEnumerable<ThreadOracleRow> CatalogueRows()
    {
        foreach (var item in PipeItems)
        foreach (var entry in ThreadCatalogue.GetEntries(item))
        {
            var itemName = ThreadCatalogue.GetItem(item).Name;
            if (item is ThreadCatalogueItem.BsppG or ThreadCatalogueItem.BsptR)
            {
                if (!IsoPipeThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                    throw new InvalidDataException(entry.Designation);
                var isG = size.Series == Iso.G;
                var basic = size.GetBasicDimensions();
                var p = isG ? basic.Pitch : StoredPitch(size.ThreadsPerInch, 6);
                var h = .640327 * p;
                var row = CatalogueRow(itemName, size.ToString(), size.NominalSize.Format(), basic.MajorDiameter, p,
                    size.ThreadsPerInch, "formula", isG ? "g" : "r", isG ? "pipe_g" : "pipe_r", isG ? "parallel" : "taper_r");
                row.Add("pitch_diameter_mm", new NumberCell(Round(basic.MajorDiameter - h)));
                row.Add("minor_diameter_mm", new NumberCell(Round(basic.MajorDiameter - 2 * h)));
                row.Add("thread_depth_mm", new NumberCell(Round(h)));
                row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
                yield return row;
            }
            else
            {
                if (!AmericanPipeThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                    throw new InvalidDataException(entry.Designation);
                var p = StoredPitch(size.ThreadsPerInch, size.Series switch { Us.Npt => 6, Us.Nptf => 5, _ => 4 });
                var (family, series) = Ids(size.Series);
                var designation = Designation(size);
                var nominal = size.NominalSize.Format(hyphenated: true);
                ThreadOracleRow row;
                if (size.IsTapered)
                {
                    var d = (double)((decimal)size.GetBasicDimensions().OutsideDiameter * 25.4m);
                    var di = d / 25.4;
                    var pi = p / 25.4;
                    row = CatalogueRow(itemName, designation, nominal, d, p, size.ThreadsPerInch, "formula", "npt", family, series);
                    row.Add("pitch_diameter_at_small_end_E0_mm", new NumberCell(Round((di - (.05 * di + 1.1) * pi) * 25.4)));
                    row.Add("effective_thread_length_L2_mm", new NumberCell(Round((.8 * di + 6.8) * pi * 25.4)));
                    row.Add("thread_height_mm", new NumberCell(Round(.8 * p)));
                }
                else
                {
                    var fit = size.Series == Us.Npsm ? AmericanPipeThreadClass.A2 : AmericanPipeThreadClass.External;
                    var limits = size.GetClassLimits(fit).Diameters;
                    row = CatalogueRow(itemName, designation, nominal, Millimetres(limits.Major.Maximum!.Value), p, size.ThreadsPerInch,
                        "computed when collected", "straight", family, series);
                    row.Add("pitch_diameter_mm", new NumberCell(Millimetres(limits.Pitch.Maximum!.Value)));
                }
                row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
                yield return row;
            }
        }
    }

    [Test]
    public async Task Parallel_G_limits_should_preserve_all_open_diameter_bounds_and_their_notes()
    {
        var rows = new List<ThreadOracleRow>();
        foreach (var size in IsoPipeThreadCatalogue.GetSizes(Iso.G))
        foreach (var fit in size.AvailableClasses)
        {
            var limits = size.GetClassLimits(fit);
            var inside = fit == IsoPipeThreadClass.Internal;
            var row = LimitsRow("pipe_g", "parallel", size.ToString(), inside ? "" : IsoPipeThreadGeometry.GetClassName(fit), limits.Side);
            AddDiameters(row, limits.Diameters, "_mm");
            row.Add("note", new TextCell(inside
                ? "the internal thread has one class; its major diameter has no upper limit in the table"
                : "the minor diameter of the external thread has no lower limit in the table"));
            rows.Add(row);
        }
        await CheckRows(rows, ThreadOracleCsv.Read("solidcore-pipe-g-limits.csv"), 72);
    }

    [Test]
    public async Task ISO_7_rows_should_distinguish_external_and_internal_taper_gauges_and_parallel_limits()
    {
        const string turns = "the turns of thread are the standard's mandatory figure, the millimetres informative";
        var rows = new List<ThreadOracleRow>();
        foreach (var external in IsoPipeThreadCatalogue.GetSizes(Iso.R))
        foreach (var series in new[] { Iso.R, Iso.Rc, Iso.Rp })
        {
            if (!IsoPipeThreadCatalogue.TryFind(series, external.NominalSize, out var size))
                throw new InvalidDataException(external.ToString());
            var b = size.GetBasicDimensions();
            var gauge = size.IsTapered ? size.GetGauge() : (IsoPipeThreadGauge?)null;
            var limits = series == Iso.Rp ? size.GetClassLimits(IsoPipeThreadClass.Internal) : (IsoPipeThreadClassLimits?)null;
            var row = new ThreadOracleRow($"{external}|{size}");
            row.Add("family_id", new TextCell("pipe_r"));
            row.Add("series", new TextCell("taper_r"));
            row.Add("designation", new TextCell(external.ToString()));
            row.Add("thread", new TextCell(size.ToString()));
            row.Add("side", new TextCell(series == Iso.R ? "external" : "internal"));
            row.Add("form", new TextCell(size.IsTapered ? "taper 1:16" : "parallel"));
            row.Add("major_gauge_mm", new NumberCell(b.MajorDiameter));
            row.Add("pitch_gauge_mm", new NumberCell(b.PitchDiameter));
            row.Add("minor_gauge_mm", new NumberCell(b.MinorDiameter));
            row.Add("gauge_length_mm", ThreadOracleCell.OptionalNumber(gauge?.Length?.Nominal));
            row.Add("gauge_length_max_mm", ThreadOracleCell.OptionalNumber(gauge?.Length?.Maximum));
            row.Add("gauge_length_min_mm", ThreadOracleCell.OptionalNumber(gauge?.Length?.Minimum));
            var tolerance = gauge?.Tolerance ?? IsoPipeThreadGeometry.GetInternalGaugeTolerance(size.NominalSize);
            row.Add("tolerance_turns", new TextCell(tolerance.ToString()));
            row.Add("tolerance_mm", ThreadOracleCell.OptionalNumber(gauge?.ToleranceMillimetres));
            row.Add("useful_thread_min_mm", ThreadOracleCell.OptionalNumber(gauge?.UsefulThreadLengths?.AtNominalGauge));
            row.Add("useful_thread_min_at_longest_gauge_length_mm", ThreadOracleCell.OptionalNumber(gauge?.UsefulThreadLengths?.AtLongestGauge));
            row.Add("useful_thread_min_at_shortest_gauge_length_mm", ThreadOracleCell.OptionalNumber(gauge?.UsefulThreadLengths?.AtShortestGauge));
            row.Add("fitting_allowance_turns", new TextCell(gauge?.FittingAllowance?.ToString() ?? ""));
            row.Add("fitting_allowance_mm", ThreadOracleCell.OptionalNumber(gauge?.FittingAllowanceMillimetres));
            row.Add("diametral_tolerance_mm", ThreadOracleCell.OptionalNumber(limits?.DiametralTolerance));
            row.Add("pitch_max_mm", ThreadOracleCell.OptionalNumber(limits?.Diameters.Pitch.Maximum));
            row.Add("pitch_min_mm", ThreadOracleCell.OptionalNumber(limits?.Diameters.Pitch.Minimum));
            row.Add("minor_max_mm", ThreadOracleCell.OptionalNumber(limits?.Diameters.Minor.Maximum));
            row.Add("minor_min_mm", ThreadOracleCell.OptionalNumber(limits?.Diameters.Minor.Minimum));
            row.Add("note", new TextCell(series switch
            {
                Iso.R => "the tolerance is on the gauge length, the distance of the gauge plane from the small end; " + turns,
                Iso.Rc => "the gauge plane lies half a pitch behind the face of the internally threaded part; the tolerance is on that position; " + turns,
                _ => "the diametral tolerance is the turns named times the pitch over 16, either way from the gauge diameters; the standard's table gives no limits for the major diameter",
            }));
            rows.Add(row);
        }
        await CheckRows(rows, ThreadOracleCsv.Read("solidcore-pipe-r-limits.csv"), 45);
    }

    [Test]
    public async Task American_taper_rows_should_match_gauge_planes_form_ranges_and_lead_notes()
    {
        var rows = new List<ThreadOracleRow>();
        foreach (var series in new[] { Us.Npt, Us.Nptf })
        foreach (var size in MasterSizes(series))
        foreach (var side in new[] { ThreadSide.External, ThreadSide.Internal })
        {
            var (family, id) = Ids(series);
            var gauge = size.GetGauge(side);
            var form = gauge.Form;
            var row = LimitsRow(family, id, Designation(size), "", gauge.Side);
            row.Add("gauged_at", new TextCell(gauge.Plane == AmericanPipeGaugePlane.EndOfPipe
                ? "the end of the pipe (basic pitch diameter E0): the face of the ring gauge is flush with it at basic size"
                : "the end of the fitting, or the bottom of its chamfer (basic pitch diameter E1): the notch of the plug gauge is flush with it at basic size"));
            row.Add("tolerance_turns", new NumberCell(gauge.ToleranceTurns));
            row.Add("pitch_limits_are", new TextCell("one turn of the working gauge either way, as a diameter, for a thread of basic taper (not limits of size the handbook prints)"));
            AddPitch("pitch_basic", gauge.BasicPitchDiameter);
            AddPitch("pitch_max", gauge.EquivalentPitchDiameter.Maximum);
            AddPitch("pitch_min", gauge.EquivalentPitchDiameter.Minimum);
            row.Add("taper_basic_in_per_ft", new NumberCell(gauge.BasicTaperInchesPerFoot));
            AddRange("taper", "_in_per_ft", form.TaperInchesPerFoot);
            AddRange("thread_height", "_in", form.ThreadHeight);
            AddRange("crest_truncation", "_in", form.CrestTruncation);
            AddRange("root_truncation", "_in", form.RootTruncation);
            AddRange("crest_flat", "_in", form.CrestFlat);
            AddRange("root_flat", "_in", form.RootFlat);
            row.Add("lead_tolerance_in", new NumberCell(form.LeadTolerance));
            row.Add("angle_tolerance_deg", new NumberCell(form.AngleToleranceDegrees));
            row.Add("angle_tolerance_on", new TextCell(form.AngleReference == PipeThreadAngleReference.Angle60
                ? "the 60 degree angle of the thread" : "the 30 degree half angle of the thread"));
            row.Add("note", new TextCell((series, size.ThreadsPerInchHalves) switch
            {
                (Us.Npt, <= 28) => "where the effective thread is longer than 1 in the lead tolerance is 0.003 in per inch",
                (Us.Nptf, 23) => "a thread of special length greater than 1 in takes the lead tolerance of the 2 1/2 in size (0.0040, and not more than 0.003 in in any inch)",
                (Us.Nptf, 16) => "the lead shall not be out by more than 0.003 in in any inch of thread length; the handbook doubts that the flat widths of 8 threads per inch are practicable in hard materials",
                _ => "",
            }));
            rows.Add(row);

            void AddPitch(string column, double inches)
            {
                row.Add(column + "_in", new NumberCell(inches));
                row.Add(column + "_mm", new NumberCell(Millimetres(inches)));
            }
            void AddRange(string column, string unit, PipeFormRange range)
            {
                row.Add(column + "_min" + unit, new NumberCell(range.Minimum));
                row.Add(column + "_max" + unit, new NumberCell(range.Maximum));
            }
        }
        await CheckRows(rows, ThreadOracleCsv.Read("solidcore-pipe-npt-limits.csv"), 72);
    }

    [Test]
    public async Task American_straight_rows_should_keep_the_handbook_size_class_and_unit_order()
    {
        var rows = new List<ThreadOracleRow>();
        foreach (var series in new[] { Us.Npsf, Us.Npsi, Us.Npsm, Us.Npsc, Us.Npsl })
        foreach (var size in MasterSizes(series))
        foreach (var fit in size.AvailableClasses)
        {
            var limits = size.GetClassLimits(fit);
            var (family, id) = Ids(series);
            var cls = fit is AmericanPipeThreadClass.A2 or AmericanPipeThreadClass.B2 ? AmericanPipeThreadGeometry.GetClassName(fit) : "";
            var row = LimitsRow(family, id, Designation(size), cls, limits.Side);
            row.Add("allowance_in", ThreadOracleCell.OptionalNumber(limits.Allowance));
            AddDiameters(row, limits.Diameters, "_in");
            if (!limits.Diameters.TryConvertInchesToMillimetres(out var mm))
                throw new InvalidDataException(size.ToString());
            AddDiameters(row, mm, "_mm");
            row.Add("length_of_engagement_basis", new ThreadOracleCell.Empty());
            rows.Add(row);
        }
        await CheckRows(rows, ThreadOracleCsv.Read("solidcore-pipe-straight-limits.csv"), 93);
    }

    private static ThreadOracleRow CatalogueRow(string item, string designation, string nominal, double major, double pitch,
        double tpi, string source, string file, string family, string series)
    {
        var row = new ThreadOracleRow($"{item}|{designation}");
        row.Add("group", new TextCell("2. Pipe and sealing threads"));
        row.Add("item", new TextCell(item));
        row.Add("designation", new TextCell(designation));
        row.Add("nominal", new TextCell(nominal));
        row.Add("major_diameter_mm", new NumberCell(Round(major)));
        row.Add("pitch_mm", new NumberCell(Round(pitch, 5)));
        row.Add("tpi", new NumberCell(tpi));
        row.Add("dimensions_from", new TextCell(source));
        row.Add("class_limits_in", new TextCell($"limits-pipe-{file}.csv"));
        row.Add("source_family", new TextCell(family));
        row.Add("series", new TextCell(series));
        return row;
    }

    private static ThreadOracleRow LimitsRow(string family, string series, string designation, string cls, ThreadSide side)
    {
        var sideName = side == ThreadSide.External ? "external" : "internal";
        var row = new ThreadOracleRow(family == "pipe_g" ? $"{designation}|{cls}|{sideName}" : $"{series}|{designation}|{sideName}");
        row.Add("family_id", new TextCell(family));
        row.Add("series", new TextCell(series));
        row.Add("designation", new TextCell(designation));
        row.Add("class", new TextCell(cls));
        row.Add("side", new TextCell(sideName));
        return row;
    }

    private static void AddDiameters(ThreadOracleRow row, ThreadSizeLimits diameters, string unit)
    {
        row.Add("major_max" + unit, ThreadOracleCell.OptionalNumber(diameters.Major.Maximum));
        row.Add("major_min" + unit, ThreadOracleCell.OptionalNumber(diameters.Major.Minimum));
        row.Add("pitch_max" + unit, ThreadOracleCell.OptionalNumber(diameters.Pitch.Maximum));
        row.Add("pitch_min" + unit, ThreadOracleCell.OptionalNumber(diameters.Pitch.Minimum));
        row.Add("minor_max" + unit, ThreadOracleCell.OptionalNumber(diameters.Minor.Maximum));
        row.Add("minor_min" + unit, ThreadOracleCell.OptionalNumber(diameters.Minor.Minimum));
    }

    private static IEnumerable<AmericanPipeThreadSize> MasterSizes(Us series)
    {
        uint[] order = series switch
        {
            Us.Nptf => [2, 4, 6, 8, 12, 16, 20, 24, 32, 40, 48, 1],
            Us.Npsi => [1, 4, 6, 8, 12, 2, 16],
            _ => [],
        };
        if (order.Length == 0)
            return AmericanPipeThreadCatalogue.GetSizes(series);
        return order.Select(n => AmericanPipeThreadCatalogue.TryFind(series, new PipeNominalSize(n), out var size)
            ? size : throw new InvalidDataException($"{series} {n}/16"));
    }

    private static string Designation(AmericanPipeThreadSize size)
    {
        var nominal = size.NominalSize.Format(hyphenated: true);
        var symbol = AmericanPipeThreadCatalogue.GetSymbol(size.Series);
        return size.Series switch
        {
            Us.Npt => $"{nominal} {symbol}",
            Us.Nptf or Us.Npsc or Us.Npsi => $"{nominal}-{size.ThreadsPerInch.ToString("0.#", CultureInfo.InvariantCulture)} {symbol}",
            _ => size.ToString(),
        };
    }

    private static (string Family, string Series) Ids(Us series) => series == Us.Npt ? ("pipe_npt", "pipe_taper") :
        ("pipe_us_other", AmericanPipeThreadCatalogue.GetSymbol(series).ToLowerInvariant());

    private static double StoredPitch(double tpi, int places) => (double)decimal.Round(25.4m / (decimal)tpi, places, MidpointRounding.ToEven);
    private static double Millimetres(double inches) => Round(inches * 25.4);
    private static double Round(double x, int places = 4) => ThreadNumberRounding.TryRoundToEven(x, places, out var result) ? result :
        throw new InvalidDataException("The collected pipe thread dimensions are finite.");

    private static async Task CheckRows(IEnumerable<ThreadOracleRow> rows, IEnumerable<Dictionary<string, string>> csv, int count)
    {
        var expected = csv.ToArray();
        var generated = rows.ToArray();
        await Assert.That(expected.Length).IsEqualTo(count);
        await Assert.That(generated.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < generated.Length; i++)
            await generated[i].Check(expected[i]);
    }
}
