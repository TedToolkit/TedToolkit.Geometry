// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays threads/catalogue/oracle.rs::readings_of and the independent family readers.

using System.Text;

namespace TedToolkit.Geometry.Tests;

internal sealed class AggregateThreadDesignationOracleTests
{
    [Test]
    public async Task Every_published_spelling_should_have_exactly_one_family_reading_and_find_the_same_listed_size()
    {
        var listed = ThreadCatalogue.GetItems().SelectMany(item => ThreadCatalogue.GetEntries(item.Item))
            .ToDictionary(entry => (ThreadCatalogue.GetItem(entry.Item).Family, entry.Designation));
        var n = 0;
        foreach (var row in ThreadOracleCsv.Read("solidcore-thread-catalogue.csv"))
        {
            var designation = row["designation"];
            var matches = Readings(designation, listed);
            await Assert.That(matches.Count).IsEqualTo(1).Because(designation);
            await Assert.That(ThreadCatalogue.TryReadDesignation(designation, out var reading)).IsTrue();
            await Assert.That(matches[0]).IsEqualTo(reading.Thread);
            await Assert.That(ThreadCatalogue.TryReadDesignation(matches[0].Designation, out var own)).IsTrue();
            await Assert.That(own.Thread).IsEqualTo(reading.Thread);
            n++;
        }
        await Assert.That(n).IsEqualTo(2176);
        // Rc and Rp have family sizes and gauges, yet are not separate aggregate catalogue rows.
        await Assert.That(Readings("Rc 1/2", listed).Count).IsEqualTo(0);
        await Assert.That(Readings("Rp 1/2", listed).Count).IsEqualTo(0);
        await Assert.That(Readings(new string('é', 33), listed).Count).IsEqualTo(0);
    }

    private static List<ThreadCatalogueEntry> Readings(string text,
        Dictionary<(ThreadCatalogueFamily, string), ThreadCatalogueEntry> listed)
    {
        var found = new List<ThreadCatalogueEntry>();
        if (text.Length > 64 || Encoding.UTF8.GetByteCount(text) > 64)
            return found;
        if (MetricThreadCatalogue.TryParseDesignation(text, out var metric))
            Add(ThreadCatalogueFamily.Metric, metric.ToString());
        if (UnifiedThreadCatalogue.TryParseDesignation(text, out var unified))
            Add(ThreadCatalogueFamily.Unified, unified.ToString());
        if (UnjThreadCatalogue.TryParseDesignation(text, out var unj))
            Add(ThreadCatalogueFamily.Unj, unj.ToString());
        if (IsoPipeThreadCatalogue.TryParseDesignation(text, out var iso))
            Add(ThreadCatalogueFamily.Pipe, iso.ToString());
        if (AmericanPipeThreadCatalogue.TryParseDesignation(text, out var pipe))
            Add(ThreadCatalogueFamily.Pipe, pipe.ToString());
        if (HoseThreadCatalogue.TryParseDesignation(text, out var hose))
            Add(ThreadCatalogueFamily.Hose, hose.ToString());
        if (PgThreadCatalogue.TryParseDesignation(text, out var pg))
            Add(ThreadCatalogueFamily.Pg, pg.ToString());
        if (AcmeThreadCatalogue.TryParseDesignation(text, out var acme))
            Add(ThreadCatalogueFamily.Acme, acme.ToString());
        if (TrapezoidalThreadCatalogue.TryParseDesignation(text, out var trapezoid))
            Add(ThreadCatalogueFamily.Trapezoidal, trapezoid.ToString());
        if (SquareThreadCatalogue.TryParseDesignation(text, out var square))
            Add(ThreadCatalogueFamily.Square, square.ToString());
        if (ButtressThreadCatalogue.TryParseDesignation(text, out var buttress))
            Add(ThreadCatalogueFamily.Buttress, buttress.ToString());
        if (WhitworthThreadCatalogue.TryParseDesignation(text, out var whitworth))
            Add(ThreadCatalogueFamily.Whitworth, whitworth.ToString());
        if (KnuckleThreadCatalogue.TryParseDesignation(text, out var knuckle))
            Add(ThreadCatalogueFamily.Knuckle, knuckle.ToString());
        if (StiThreadCatalogue.TryParseDesignation(text, out var sti))
            Add(ThreadCatalogueFamily.Sti, sti.ToString());
        return found;

        void Add(ThreadCatalogueFamily family, string designation)
        {
            if (listed.TryGetValue((family, designation), out var entry))
                found.Add(entry);
        }
    }
}
