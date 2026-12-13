// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays threads/catalogue/oracle.rs and the six comparison groups of threads/tests/catalogue.rs.

using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;
using Item = TedToolkit.Geometry.ThreadCatalogueItem;
using Family = TedToolkit.Geometry.ThreadCatalogueFamily;

namespace TedToolkit.Geometry.Tests;

internal sealed class AggregateThreadCatalogueOracleTests
{
    [Test]
    public async Task All_catalogue_cells_should_be_compared_or_accounted_for_in_the_native_groups()
    {
        var expected = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").ToArray();
        var families = OrderedFamilyRows().ToArray();
        var entries = ThreadCatalogue.GetItems().SelectMany(item => ThreadCatalogue.GetEntries(item.Item)).ToArray();
        var drills = BuildDrillRows(families, entries);
        var rows = Merge(families, drills);
        await Assert.That(rows.Count).IsEqualTo(2176);
        await Assert.That(expected.Length).IsEqualTo(rows.Count);
        await Assert.That(entries.Length).IsEqualTo(rows.Count);
        var seen = new HashSet<string>(StringComparer.Ordinal);
        var checkedRules = 0;
        var checkedDrills = 0;
        var collectedDrills = 0;
        var checkedSti = 0;
        var checkedGradeA = 0;
        var named = 0;
        var gradeCounts = new Dictionary<string, int> { ["A"] = 0, ["B"] = 0, ["C"] = 0 };
        for (var i = 0; i < rows.Count; i++)
        {
            var row = rows[i];
            var raw = expected[i];
            var key = raw["item"] + "|" + raw["designation"];
            await Assert.That(seen.Add(row.Key)).IsTrue().Because(key);
            await Assert.That(row.Key).IsEqualTo(key);
            await Assert.That(ThreadCatalogue.TryReadDesignation(raw["designation"], out var reading)).IsTrue().Because(key);
            await Assert.That(reading.Thread).IsEqualTo(entries[i]).Because(key);
            await Assert.That(raw.Count).IsEqualTo(29);
            var sti = reading.Thread.Item is Item.StiMetric or Item.StiInch;
            var collected = raw["tap_drill_from"] == "collected" && reading.Thread.Item != Item.Pg;
            var grade = raw["grade"];
            gradeCounts[grade]++;
            await Assert.That(ThreadCatalogue.TryGetClasses(raw["designation"], out var classes)).IsTrue().Because(key);
            await Assert.That(!classes.IsEmpty).IsEqualTo(grade == "A").Because(key);
            await Assert.That(raw["class_limits_in"].Length != 0).IsEqualTo(grade == "A").Because(key);
            foreach (var (column, text) in raw)
            {
                var cell = row.Find(column);
                if (ThreadOracleRow.TapDrillColumns.Contains(column))
                {
                    if (collected && column != "tap_drills_in")
                    {
                        if (cell == null || !cell.Matches(""))
                            throw new InvalidDataException($"{key} {column} must be empty in the generated publisher-only row.");
                        named++;
                        continue;
                    }
                    if (collected)
                        collectedDrills++;
                    else
                        checkedDrills++;
                }
                else if (column is "grade" or "evidence" or "publishers")
                {
                    if (sti)
                        checkedSti++;
                    else if (column == "grade" && grade == "A")
                        checkedGradeA++;
                    else
                    {
                        if (cell != null)
                            throw new InvalidDataException($"{key} {column} has no rule in the source catalogue.");
                        named++;
                        continue;
                    }
                }
                else
                    checkedRules++;
                if (cell == null || !cell.Matches(text))
                    throw new InvalidDataException($"{key} {column} generated {cell}, CSV contains '{text}'.");
            }
        }
        await Assert.That(checkedRules).IsEqualTo(2176 * 23);
        await Assert.That(checkedDrills).IsEqualTo(1844 * 3);
        await Assert.That(collectedDrills).IsEqualTo(332);
        await Assert.That(checkedSti).IsEqualTo(91 * 3);
        await Assert.That(checkedGradeA).IsEqualTo(1762);
        await Assert.That(named).IsEqualTo(5157);
        await Assert.That(checkedRules + checkedDrills + collectedDrills + checkedSti + checkedGradeA).IsEqualTo(57947);
        await Assert.That((gradeCounts["A"], gradeCounts["B"], gradeCounts["C"])).IsEqualTo((1814, 297, 65));
    }

    [Test]
    public async Task The_merge_should_require_equal_counts_aligned_keys_and_a_readable_designation()
    {
        var rows = ThreadFamilyCatalogueRows.Pg().Take(2).ToArray();
        var entries = ThreadCatalogue.GetEntries(Item.Pg).Take(2).ToArray();
        var drills = BuildDrillRows(rows, entries);
        await Assert.That(() => Merge(rows, drills[..1])).Throws<InvalidDataException>();
        await Assert.That(() => Merge(rows, [drills[1], drills[0]])).Throws<InvalidDataException>();
        var reversed = BuildDrillRows([rows[1], rows[0]], entries);
        await Assert.That(reversed[0].Key).IsEqualTo(rows[0].Key);
        await Assert.That(() => Merge([rows[1], rows[0]], reversed)).Throws<InvalidDataException>();
        await Assert.That(() => BuildDrillRows([rows[0], rows[0]], entries)).Throws<InvalidDataException>();
        await Assert.That(() => BuildDrillRows(rows, [entries[0]])).Throws<InvalidDataException>();
        await Assert.That(() => BuildDrillRows([rows[0]], entries)).Throws<InvalidDataException>();
        var unknown = new ThreadOracleRow("Pg|unrecognized");
        unknown.Add("item", new TextCell("Pg"));
        unknown.Add("designation", new TextCell("unrecognized"));
        await Assert.That(() => Merge([unknown], [new ThreadOracleRow(unknown.Key)])).Throws<InvalidDataException>();
        // Pg already contributes two family drill cells. The drill view must replace both without duplicating them.
        var drill = new ThreadOracleRow(rows[0].Key);
        foreach (var column in ThreadOracleRow.TapDrillColumns)
            drill.Add(column, new ThreadOracleCell.Empty());
        var merged = Merge([rows[0]], [drill]).Single();
        foreach (var column in ThreadOracleRow.TapDrillColumns)
        {
            await Assert.That(merged.Cells.Count(c => c.Column == column)).IsEqualTo(1);
            await Assert.That(merged.Find(column) is ThreadOracleCell.Empty).IsTrue();
        }
    }

    private static IEnumerable<ThreadOracleRow> OrderedFamilyRows()
    {
        // OrderBy is stable, preserving each family's original order within a catalogue item.
        return FamilyRows().OrderBy(row => ThreadCatalogue.TryGetItem(Text(row, "item"), out var item) ? (int)item.Item : int.MaxValue);
    }

    private static IEnumerable<ThreadOracleRow> FamilyRows() =>
        ByItem(Family.Acme, ThreadFamilyCatalogueRows.Acme)
        .Concat(ByItem(Family.Buttress, ButtressThreadOracleTests.CatalogueRows))
        .Concat(ThreadFamilyCatalogueRows.Hose())
        .Concat(ThreadFamilyCatalogueRows.Knuckle())
        .Concat(ByItem(Family.Metric, MetricThreadOracleTests.CatalogueRows))
        .Concat(ThreadFamilyCatalogueRows.Pg())
        .Concat(PipeThreadOracleTests.CatalogueRows())
        .Concat(ThreadFamilyCatalogueRows.Square())
        .Concat(ByItem(Family.Sti, StiThreadOracleTests.CatalogueRows))
        .Concat(TrapezoidalThreadOracleTests.CatalogueRows())
        .Concat(ByItem(Family.Unified, UnifiedThreadOracleTests.CatalogueRows))
        .Concat(UnjThreadOracleTests.CatalogueRows())
        .Concat(ByItem(Family.Whitworth, ThreadFamilyCatalogueRows.Whitworth));

    private static IEnumerable<ThreadOracleRow> ByItem(Family family, Func<Item, IEnumerable<ThreadOracleRow>> rows) =>
        ThreadCatalogue.GetItems(family).SelectMany(item => rows(item.Item));

    private static ThreadOracleRow[] BuildDrillRows(IEnumerable<ThreadOracleRow> families, IEnumerable<ThreadCatalogueEntry> listing)
    {
        // The drill view has its own public enumeration. The map translates a canonical
        // (item, designation) to the stored spelling without imposing the family's order.
        var publishedKeys = new Dictionary<(Item, string), string>();
        foreach (var row in families)
        {
            var designation = Text(row, "designation");
            if (!ThreadCatalogue.TryGetItem(Text(row, "item"), out var item) ||
                !ThreadCatalogue.TryReadDesignation(designation, out var reading) || reading.Thread.Item != item.Item ||
                !publishedKeys.TryAdd((item.Item, reading.Thread.Designation), row.Key))
                throw new InvalidDataException($"Unresolved or duplicate family row {row.Key}.");
        }
        var drills = new List<ThreadOracleRow>();
        foreach (var entry in listing)
        {
            if (!publishedKeys.Remove((entry.Item, entry.Designation), out var key))
                throw new InvalidDataException($"Missing or duplicate catalogue entry {entry.Item}|{entry.Designation}.");
            drills.Add(TapDrillOracleTests.CatalogueDrillRow(key, entry.Designation));
        }
        if (publishedKeys.Count != 0)
            throw new InvalidDataException("Some family rows have no entry in the tap drill listing.");
        return drills.ToArray();
    }

    private static List<ThreadOracleRow> Merge(IReadOnlyList<ThreadOracleRow> families, IReadOnlyList<ThreadOracleRow> drills)
    {
        if (families.Count != drills.Count)
            throw new InvalidDataException("The family and tap drill row counts differ.");
        var result = new List<ThreadOracleRow>(families.Count);
        for (var i = 0; i < families.Count; i++)
        {
            var family = families[i];
            var drill = drills[i];
            if (family.Key != drill.Key)
                throw new InvalidDataException($"Tap drill row {drill.Key} does not match family row {family.Key}.");
            if (!ThreadCatalogue.TryGetClasses(Text(family, "designation"), out var classes))
                throw new InvalidDataException($"Unrecognized thread in {family.Key}.");
            var row = new ThreadOracleRow(family.Key);
            foreach (var (column, cell) in family.Cells)
                if (!ThreadOracleRow.TapDrillColumns.Contains(column))
                    row.Add(column, cell);
            foreach (var (column, cell) in drill.Cells)
                row.Add(column, cell);
            if (!classes.IsEmpty && Text(family, "item") is not ("STI, inch" or "STI, metric"))
                row.Add("grade", new TextCell("A"));
            result.Add(row);
        }
        return result;
    }

    private static string Text(ThreadOracleRow row, string column) => row.Find(column) is TextCell text ? text.Value : "";
}
