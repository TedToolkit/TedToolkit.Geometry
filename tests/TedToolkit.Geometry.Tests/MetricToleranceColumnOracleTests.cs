// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts threads/metric/oracle.rs::column and the ISO 965 table comparison.

using System.Globalization;

namespace TedToolkit.Geometry.Tests;

internal sealed class MetricToleranceColumnOracleTests
{
    [Test]
    [Arguments("iso965_crest_tolerances", 25)]
    [Arguments("iso965_pitch_diameter_tolerances", 47)]
    public async Task Should_read_each_case_sensitive_grade_column_at_its_published_pitch(string table, int expectedRows)
    {
        var rows = ThreadOracleCsv.Read("solidcore-thread-tables-all.csv").Where(r => r["table"] == table).ToArray();
        await Assert.That(rows.Length).IsEqualTo(expectedRows);
        foreach (var row in rows)
        {
            var fields = row["row"].Split(" | ", StringSplitOptions.None).Select(field => field.Split(": ", 2))
                .ToDictionary(pair => pair[0], pair => pair[1], StringComparer.Ordinal);
            var pitch = double.Parse(fields["pitch mm"], CultureInfo.InvariantCulture);
            var pitchDiameter = table == "iso965_pitch_diameter_tolerances";
            foreach (var side in new[] { ThreadSide.External, ThreadSide.Internal })
            foreach (var grade in Enumerable.Range(3, 7))
            {
                var symbol = (pitchDiameter, side) switch
                {
                    (true, ThreadSide.Internal) => "TD2",
                    (true, ThreadSide.External) => "Td2",
                    (false, ThreadSide.Internal) => "TD1",
                    _ => "Td",
                };
                var column = FormattableString.Invariant($"{symbol} grade {grade}");
                var actual = pitchDiameter
                    ? IsoMetricThreadTolerance.GetTabulatedPitchTolerance(double.Parse(fields["up to mm"], CultureInfo.InvariantCulture),
                        pitch, side, grade)?.ToleranceMicrometres
                    : IsoMetricThreadTolerance.GetTabulatedCrestTolerance(pitch, side, grade);
                if (fields.TryGetValue(column, out var published) && published != "None")
                    await Assert.That(actual).IsEqualTo(double.Parse(published, CultureInfo.InvariantCulture)).Because($"{pitch} {column}");
                else
                    await Assert.That(actual).IsNull().Because($"{pitch} {column}");
            }
        }
    }
}
