// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the three published drill views in solidcore/src/threads/tap_drills/oracle.rs.

using System.Globalization;
using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;
using NumberCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Number;

namespace TedToolkit.Geometry.Tests;

internal sealed class TapDrillOracleTests
{
    private const string IsoSource = "ISO 2306:1972";
    private const string OldHandbook = "Handbook H28 (1969), tables A3.1 and A3.2";
    private const string NewHandbook = "FED-STD-H28/2B (1991), tables II.A.1 and II.A.2";

    [Test]
    public async Task Should_match_all_six_iso_tables_in_published_order()
    {
        var expected = ThreadOracleCsv.Read("solidcore-tap-drills-iso.csv").ToArray();
        await Assert.That(expected.Length).IsEqualTo(198);
        var index = 0;
        foreach (var (item, system) in new[]
                 {
                     (ThreadCatalogueItem.IsoMetricCoarse, "ISO metric coarse"), (ThreadCatalogueItem.IsoMetricFine, "ISO metric fine"),
                     (ThreadCatalogueItem.Unc, "UNC"), (ThreadCatalogueItem.Unf, "UNF"),
                     (ThreadCatalogueItem.BsppG, "G (ISO 228)"), (ThreadCatalogueItem.BsptR, "Rp (ISO 7)"),
                 })
        {
            var entries = ThreadCatalogue.GetEntries(item).AsEnumerable();
            if (item == ThreadCatalogueItem.IsoMetricFine)
                entries = entries.OrderBy(e => e.PitchMillimetres).ThenBy(e => e.MajorDiameterMillimetres);
            foreach (var entry in entries)
            {
                var name = entry.Designation;
                if (item == ThreadCatalogueItem.BsptR)
                    name = "Rp" + name[1..];
                await Assert.That(ThreadCatalogue.TryGetTapDrills(name, out var candidates)).IsTrue();
                var drill = candidates.Select(d => d.Published).SingleOrDefault(d => d?.Class == ThreadTapDrillClass.Iso2306);
                if (drill == null)
                    continue;

                string nominal;
                double? tpi = null;
                var major = entry.MajorDiameterMillimetres;
                if (item is ThreadCatalogueItem.Unc or ThreadCatalogueItem.Unf)
                {
                    await Assert.That(UnifiedThreadCatalogue.TryParseDesignation(name, out var size)).IsTrue();
                    name = size.FormatDesignation(hyphenated: false);
                    nominal = size.Nominal.Format();
                    tpi = size.Tpi.Value;
                    major = Round(major, 4);
                }
                else if (item is ThreadCatalogueItem.BsppG or ThreadCatalogueItem.BsptR)
                {
                    await Assert.That(IsoPipeThreadCatalogue.TryParseDesignation(name, out var size)).IsTrue();
                    nominal = size.NominalSize.Format();
                    tpi = size.ThreadsPerInch;
                }
                else
                    nominal = major.ToString("0.##", CultureInfo.InvariantCulture);

                var row = new ThreadOracleRow($"{system}|{name}");
                row.Add("thread_system", new TextCell(system));
                row.Add("designation", new TextCell(name));
                row.Add("nominal", new TextCell(nominal));
                row.Add("major_diameter_mm", new NumberCell(major));
                row.Add("tpi", ThreadOracleCell.OptionalNumber(tpi));
                row.Add("pitch_mm", new NumberCell(tpi.HasValue ? Round(25.4 / tpi.Value, 5) : entry.PitchMillimetres));
                row.Add("drill_mm", new NumberCell(drill.DiameterMillimetres));
                row.Add("percent_of_thread", ThreadOracleCell.OptionalNumber(drill.PercentOfThread));
                row.Add("table", new NumberCell(1 + (int)drill.Table));
                row.Add("read_in", new TextCell(IsoSource));
                var notes = new List<string>();
                if (drill.IsMarkedOutsideIsoR235)
                    notes.Add("the drill is marked: not shown in ISO/R 235 (the list of drill diameters of its day)");
                if (name == "G 3/8")
                    notes.Add("the standard prints 16.395 for the upper limit of this thread's minor diameter; the lower limit plus the tolerance of this pitch (0.445, as for 1/4) gives 15.395, which is what ISO 228-1 has");
                if (name == "#10-32 UNF")
                    notes.Add("the standard prints the upper limit of the minor diameter for class 3B (4.168) above that for class 2B (4.166)");
                row.Add("note", new TextCell(string.Join("; ", notes)));
                await row.Check(expected[index++]);
            }
        }
        await Assert.That(index).IsEqualTo(expected.Length);
    }

    [Test]
    public async Task Should_match_handbook_editions_probable_holes_and_series_membership()
    {
        var expected = ThreadOracleCsv.Read("solidcore-tap-drills-unified.csv").ToArray();
        await Assert.That(expected.Length).IsEqualTo(719);
        var index = 0;
        var sizes = UnifiedThreadCatalogue.Series.SelectMany(s => UnifiedThreadCatalogue.GetSizes(s))
            .OrderBy(s => s.Nominal.TenThousandths).ThenBy(s => s.Tpi.Halves);
        foreach (var size in sizes)
        {
            var series = UnifiedThreadCatalogue.Series.Where(s => s != UnifiedThreadSeries.Uns &&
                (s == size.Series || UnifiedThreadCatalogue.GetConstantPitch(s).HasValue &&
                    UnifiedThreadCatalogue.GetTableSizes(s).Contains((size.Nominal, size.Tpi)))).Select(UnifiedThreadCatalogue.GetSeriesName);
            var label = FormattableString.Invariant($"{size.Nominal.Format(hyphenated: true)}-{size.Tpi.Value:g}");
            foreach (var drill in UnifiedThreadTapDrills.GetDrills(size).Where(d => d.Table != UnifiedTapDrillTable.Iso2306))
            {
                var fit = drill.Table == UnifiedTapDrillTable.HandbookClass3B ? "3B" : "1B and 2B";
                var row = new ThreadOracleRow($"{label}|{fit}|{drill.DiameterInches}");
                row.Add("thread", new TextCell(label));
                row.Add("nominal_in", new NumberCell(size.Nominal.Inches));
                row.Add("tpi", new NumberCell(size.Tpi.Value));
                row.Add("series", new TextCell(string.Join("/", series.DefaultIfEmpty("UNS"))));
                row.Add("classes", new TextCell(fit));
                row.Add("drill_fraction", new TextCell(drill.FractionalInchName ?? ""));
                row.Add("drill_in", ThreadOracleCell.OptionalNumber(drill.DiameterInches));
                row.Add("drill_mm", new NumberCell(drill.DiameterMillimetres));
                row.Add("percent_of_thread", ThreadOracleCell.OptionalNumber(drill.PercentOfThread));
                row.Add("probable_oversize_in", ThreadOracleCell.OptionalNumber(drill.ProbableOversizeInches));
                row.Add("probable_hole_in", ThreadOracleCell.OptionalNumber(drill.ProbableHoleInches));
                row.Add("probable_hole_mm", ThreadOracleCell.OptionalNumber(drill.ProbableHoleMillimetres));
                row.Add("percent_of_thread_at_probable_hole", ThreadOracleCell.OptionalNumber(drill.PercentAtProbableHole));
                row.Add("read_in", new TextCell(drill.Editions switch
                {
                    UnifiedTapDrillEditions.Handbook1969 => OldHandbook,
                    UnifiedTapDrillEditions.FederalStandard1991 => NewHandbook,
                    UnifiedTapDrillEditions.Handbook1969 | UnifiedTapDrillEditions.FederalStandard1991 => OldHandbook + "; " + NewHandbook,
                    _ => throw new InvalidDataException(label),
                }));
                var note = "";
                if (drill.Editions == UnifiedTapDrillEditions.FederalStandard1991)
                {
                    if (!drill.ProbableHoleInches.HasValue)
                        note = "drill and its percentage only; the table gives no probable hole here, or it was not read";
                    else if (fit == "1B and 2B" && (size.Nominal.TenThousandths, size.Tpi.Halves, drill.DiameterInches) is
                             (10000, 28, .9219) or (10625, 32, 1))
                        note = "hole not read on this line; drill plus the oversize of the same drill's other lines";
                }
                row.Add("note", new TextCell(note));
                await row.Check(expected[index++]);
            }
        }
        await Assert.That(index).IsEqualTo(expected.Length);
    }

    [Test]
    public async Task Should_match_catalogue_drills_and_file_links_for_every_designation()
    {
        var expected = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").ToArray();
        var checkedRows = 0;
        var publisherOnly = 0;
        foreach (var item in ThreadCatalogue.GetItems())
        foreach (var entry in ThreadCatalogue.GetEntries(item.Item))
        {
            var raw = expected[checkedRows++];
            await Assert.That(item.Name).IsEqualTo(raw["item"]);
            await Assert.That(ThreadCatalogue.TryReadDesignation(raw["designation"], out var reading)).IsTrue();
            await Assert.That(reading.Thread).IsEqualTo(entry);
            var row = CatalogueDrillRow($"{item.Name}|{raw["designation"]}", entry.Designation);
            if (raw["tap_drill_from"] == "collected" && item.Item != ThreadCatalogueItem.Pg)
            {
                await Assert.That(row.Find("tap_drill_mm") is ThreadOracleCell.Empty).IsTrue();
                await Assert.That(row.Find("tap_drills_in")!.Matches(raw["tap_drills_in"])).IsTrue().Because(row.Key);
                publisherOnly++;
            }
            else
                await row.Check(raw);
        }
        await Assert.That(checkedRows).IsEqualTo(2176);
        await Assert.That(checkedRows).IsEqualTo(expected.Length);
        await Assert.That(publisherOnly).IsEqualTo(332);
    }

    internal static ThreadOracleRow CatalogueDrillRow(string key, string designation)
    {
        if (!ThreadCatalogue.TryGetTapDrills(designation, out var candidates))
            throw new InvalidDataException(key);
        var iso = candidates.Select(c => c.Published).SingleOrDefault(c => c?.Class == ThreadTapDrillClass.Iso2306);
        var pg = candidates.Where(c => c.Source == ThreadTapDrillSource.PgRule).Select(c => (double?)c.DiameterMillimetres).SingleOrDefault();
        var published = iso?.Table is ThreadTapDrillTable.MetricCoarse or ThreadTapDrillTable.MetricFine or ThreadTapDrillTable.G
            ? iso.DiameterMillimetres : (double?)null;
        var files = new List<string>();
        if (candidates.Any(c => c.Published?.Table == ThreadTapDrillTable.Handbook))
            files.Add("tap-drills-unified.csv");
        if (iso != null)
            files.Add("tap-drills-iso.csv");
        var row = new ThreadOracleRow(key);
        row.Add("tap_drill_mm", ThreadOracleCell.OptionalNumber(published ?? pg));
        row.Add("tap_drill_from", new TextCell(published.HasValue ? "ISO 2306:1972" : pg.HasValue ? "collected" : ""));
        row.Add("tap_drills_in", new TextCell(string.Join("; ", files)));
        return row;
    }

    private static double Round(double v, int places) => ThreadNumberRounding.TryRoundToEven(v, places, out var result) ? result :
        throw new InvalidDataException("The published tap drill dimensions must be finite.");
}
