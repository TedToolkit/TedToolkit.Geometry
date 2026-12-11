// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Test-only rows and cell comparisons from solidcore/src/threads/oracle.rs and threads/tests/common.rs.

using System.Globalization;

namespace TedToolkit.Geometry.Tests;

internal abstract record ThreadOracleCell
{
    internal abstract bool Matches(string text);

    internal sealed record Empty : ThreadOracleCell
    {
        internal override bool Matches(string text) => text.Length == 0;
    }

    internal sealed record Number(double Value) : ThreadOracleCell
    {
        internal override bool Matches(string text)
        {
            if (text.Contains('\0'))
                return false;
            if (text.Equals("inf", StringComparison.OrdinalIgnoreCase) || text.Equals("+inf", StringComparison.OrdinalIgnoreCase))
                return double.IsPositiveInfinity(Value);
            if (text.Equals("-inf", StringComparison.OrdinalIgnoreCase))
                return double.IsNegativeInfinity(Value);
            return double.TryParse(text, NumberStyles.AllowLeadingSign | NumberStyles.AllowDecimalPoint | NumberStyles.AllowExponent,
                CultureInfo.InvariantCulture, out var number) && number == Value && double.IsNegative(number) == double.IsNegative(Value);
        }
    }

    internal sealed record Text(string Value) : ThreadOracleCell
    {
        internal override bool Matches(string text) => text == Value;
    }

    internal sealed record Present(bool Required) : ThreadOracleCell
    {
        internal override bool Matches(string text) => (text.Length > 0) == Required;
    }

    internal sealed record Provenance(ThreadLimitProvenance Source) : ThreadOracleCell
    {
        internal override bool Matches(string text) => text == (Source switch
        {
            ThreadLimitProvenance.HandbookTable => "the handbook's table",
            ThreadLimitProvenance.HandbookConstruction => "the handbook's construction",
            ThreadLimitProvenance.SpecificationTable => "the specification's table",
            ThreadLimitProvenance.SpecificationConstruction => "the specification's construction",
            ThreadLimitProvenance.Table => "table",
            ThreadLimitProvenance.Formula => "formula",
            ThreadLimitProvenance.Standard => "standard",
            ThreadLimitProvenance.TwoPublishers => "two publishers: pitch diameter tolerance",
            ThreadLimitProvenance.ReferencePage => "reference page: pitch diameter tolerance",
            _ => throw new ArgumentOutOfRangeException(nameof(Source)),
        });
    }

    internal static ThreadOracleCell OptionalNumber(double? value) => value is { } n ? new Number(n) : new Empty();
}

internal sealed class ThreadOracleRow(string key)
{
    private static readonly string[] CatalogueColumns =
    [
        "group", "item", "designation", "nominal", "major_diameter_mm", "pitch_mm", "tpi", "pitch_diameter_mm",
        "minor_diameter_internal_mm", "root_diameter_external_mm", "minor_diameter_mm", "major_diameter_internal_mm",
        "thread_depth_mm", "crest_clearance_mm", "root_radius_external_min_mm", "root_radius_external_max_mm",
        "pitch_diameter_at_small_end_E0_mm", "effective_thread_length_L2_mm", "thread_height_mm", "tap_drill_mm",
        "tap_drill_from", "tap_drills_in", "dimensions_from", "class_limits_in", "source_family", "series",
    ];

    internal static readonly string[] TapDrillColumns = ["tap_drill_mm", "tap_drill_from", "tap_drills_in"];
    private readonly List<(string Column, ThreadOracleCell Value)> cells = [];
    internal string Key { get; } = key;
    internal IReadOnlyList<(string Column, ThreadOracleCell Value)> Cells => cells;
    internal void Add(string column, ThreadOracleCell value) => cells.Add((column, value));
    internal ThreadOracleCell? Find(string column) => cells.FirstOrDefault(cell => cell.Column == column).Value;

    internal ThreadOracleRow InCatalogueOrder()
    {
        var row = new ThreadOracleRow(Key);
        foreach (var column in CatalogueColumns)
            row.Add(column, Find(column) ?? new ThreadOracleCell.Empty());
        return row;
    }

    internal void FillCatalogue(params string[] omitted)
    {
        foreach (var column in CatalogueColumns)
            if (Find(column) == null && !omitted.Contains(column))
                Add(column, new ThreadOracleCell.Empty());
    }

    internal async Task Check(Dictionary<string, string> actual)
    {
        foreach (var (column, cell) in cells)
            await Assert.That(cell.Matches(actual[column])).IsTrue().Because($"{Key} {column} expected {cell}, found '{actual[column]}'");
    }
}
