// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Covers the row construction contracts of solidcore/src/threads/oracle.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class ThreadOracleRowTests
{
    [Test]
    public async Task Should_preserve_column_order_and_use_the_first_repeated_value()
    {
        var csv = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").First();
        var row = new ThreadOracleRow(csv["item"] + "|" + csv["designation"]);
        row.Add("designation", new ThreadOracleCell.Text(csv["designation"]));
        row.Add("designation", new ThreadOracleCell.Text("duplicate"));
        row.Add("extra", new ThreadOracleCell.Present(true));
        var ordered = row.InCatalogueOrder();
        await Assert.That(ordered.Key).IsEqualTo(row.Key);
        await Assert.That(ordered.Cells.Count).IsEqualTo(26);
        await Assert.That(ordered.Cells.Select(cell => cell.Column).SequenceEqual(
            csv.Keys.Where(name => name is not ("grade" or "evidence" or "publishers")))).IsTrue();
        await Assert.That(ordered.Find("designation")!.Matches(csv["designation"])).IsTrue();
        await Assert.That(ordered.Find("extra")).IsNull();
        await Assert.That(ordered.Find("tap_drill_mm")!.Matches("")).IsTrue();
        row.FillCatalogue(ThreadOracleRow.TapDrillColumns);
        await Assert.That(row.Cells.Count).IsEqualTo(25);
        await Assert.That(row.Cells[1].Value.Matches("duplicate")).IsTrue();
        await Assert.That(row.Find("extra")!.Matches("original cell")).IsTrue();
        foreach (var column in ThreadOracleRow.TapDrillColumns)
            await Assert.That(row.Find(column)).IsNull();
    }

    [Test]
    public async Task Should_distinguish_signed_zero_missing_numbers_and_free_text()
    {
        var negative = ThreadOracleCell.OptionalNumber(-0.0);
        await Assert.That(negative.Matches("-0.0")).IsTrue();
        await Assert.That(negative.Matches("0")).IsFalse();
        await Assert.That(negative.Matches("")).IsFalse();
        await Assert.That(ThreadOracleCell.OptionalNumber(1.25).Matches("1.25e0")).IsTrue();
        await Assert.That(ThreadOracleCell.OptionalNumber(1).Matches("1\0")).IsFalse();
        await Assert.That(ThreadOracleCell.OptionalNumber(double.PositiveInfinity).Matches("+INF")).IsTrue();
        await Assert.That(ThreadOracleCell.OptionalNumber(double.NegativeInfinity).Matches("-inf")).IsTrue();
        await Assert.That(ThreadOracleCell.OptionalNumber(double.NaN).Matches("NaN")).IsFalse();
        await Assert.That(ThreadOracleCell.OptionalNumber(null).Matches("")).IsTrue();
        await Assert.That(new ThreadOracleCell.Text("ISO").Matches("iso")).IsFalse();
        await Assert.That(new ThreadOracleCell.Present(false).Matches("")).IsTrue();
        await Assert.That(new ThreadOracleCell.Present(true).Matches(" ")).IsTrue();
        await Assert.That(new ThreadOracleCell.Provenance(ThreadLimitProvenance.TwoPublishers)
            .Matches("two publishers: pitch diameter tolerance")).IsTrue();
        await Assert.That(new ThreadOracleCell.Provenance(ThreadLimitProvenance.ReferencePage)
            .Matches("reference page: tolerance")).IsFalse();
    }
}
