// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts catalogue_rows and limits_file_rows in solidcore/src/threads/trapezoidal/oracle.rs.

using System.Globalization;
using TextCell = TedToolkit.Geometry.Tests.ThreadOracleCell.Text;

namespace TedToolkit.Geometry.Tests;

internal sealed class TrapezoidalThreadOracleTests
{
    [Test]
    public async Task Should_match_each_ISO_plan_size_and_its_published_catalogue_columns()
    {
        var actual = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").Where(row => row["item"] == "Trapezoidal (Tr)").ToArray();
        var rows = CatalogueRows().ToArray();
        await Assert.That(actual.Length).IsEqualTo(185);
        await Assert.That(rows.Length).IsEqualTo(actual.Length);
        await Assert.That(TrapezoidalThreadCatalogue.GetSizes().Select(s => s.ToString()).SequenceEqual(
            ThreadCatalogue.GetEntries(ThreadCatalogueItem.Trapezoidal).Select(e => e.Designation))).IsTrue();
        for (var i = 0; i < rows.Length; i++)
            await rows[i].Check(actual[i]);
    }

    internal static IEnumerable<ThreadOracleRow> CatalogueRows()
    {
        const string item = "Trapezoidal (Tr)";
        foreach (var entry in ThreadCatalogue.GetEntries(ThreadCatalogueItem.Trapezoidal))
        {
            if (!TrapezoidalThreadCatalogue.TryParseDesignation(entry.Designation, out var size))
                throw new InvalidDataException(entry.Designation);
            var basic = size.GetBasicDimensions();
            var designation = size.ToString();
            var row = new ThreadOracleRow($"{item}|{designation}");
            row.Add("group", new TextCell("3. Power transmission and motion threads"));
            row.Add("item", new TextCell(item));
            row.Add("designation", new TextCell(designation));
            row.Add("nominal", new TextCell(size.DiameterMillimetres.ToString(CultureInfo.InvariantCulture)));
            row.Add("major_diameter_mm", Rounded(basic.MajorDiameter, 4));
            row.Add("pitch_mm", Rounded(basic.Pitch, 5));
            row.Add("pitch_diameter_mm", Rounded(basic.PitchDiameter, 4));
            row.Add("minor_diameter_internal_mm", Rounded(basic.InternalMinorDiameter, 4));
            row.Add("root_diameter_external_mm", Rounded(basic.ExternalMinorDiameter, 4));
            row.Add("major_diameter_internal_mm", Rounded(basic.InternalMajorDiameter, 4));
            row.Add("crest_clearance_mm", Rounded(basic.CrestClearance, 4));
            row.Add("dimensions_from", new TextCell("formula"));
            row.Add("class_limits_in", new TextCell("limits-trapezoidal.csv"));
            row.Add("source_family", new TextCell("trapezoidal"));
            row.Add("series", new TextCell("all_pitches"));
            row.FillCatalogue();
            yield return row;
        }
    }

    [Test]
    public async Task Should_match_all_size_class_limits_and_append_the_two_added_plan_sizes()
    {
        var actual = ThreadOracleCsv.Read("solidcore-trapezoidal-limits.csv").ToArray();
        var sizes = TrapezoidalThreadCatalogue.GetSizes();
        var inFileOrder = sizes.OrderBy(size => (size.DiameterMillimetres, size.Pitch.Micrometres) is (16, 4000) or (160, 6000))
            .ThenBy(size => size.DiameterMillimetres).ThenBy(size => size.Pitch.Micrometres);
        await Assert.That(actual.Length).IsEqualTo(520);
        var index = 0;
        foreach (var size in inFileOrder)
        foreach (var fit in size.GetAvailableClasses())
        {
            var limits = size.GetClassLimits(fit);
            var diameters = limits.Diameters;
            var designation = size.ToString();
            var className = TrapezoidalThreadClasses.GetName(fit);
            var row = new ThreadOracleRow($"all_pitches|{designation}|{className}");
            row.Add("family_id", new TextCell("trapezoidal"));
            row.Add("series", new TextCell("all_pitches"));
            row.Add("designation", new TextCell(designation));
            row.Add("class", new TextCell(className));
            row.Add("side", new TextCell(limits.Side == ThreadSide.External ? "external" : "internal"));
            row.Add("major_max_mm", ThreadOracleCell.OptionalNumber(diameters.Major.Maximum));
            row.Add("major_min_mm", ThreadOracleCell.OptionalNumber(diameters.Major.Minimum));
            row.Add("pitch_max_mm", ThreadOracleCell.OptionalNumber(diameters.Pitch.Maximum));
            row.Add("pitch_min_mm", ThreadOracleCell.OptionalNumber(diameters.Pitch.Minimum));
            row.Add("minor_max_mm", ThreadOracleCell.OptionalNumber(diameters.Minor.Maximum));
            row.Add("minor_min_mm", ThreadOracleCell.OptionalNumber(diameters.Minor.Minimum));
            row.Add("tolerances_from", new ThreadOracleCell.Provenance(limits.HasStandardEvidence ?
                ThreadLimitProvenance.Standard : ThreadLimitProvenance.ReferencePage));
            row.Add("note", new ThreadOracleCell.Present(limits.Side == ThreadSide.Internal &&
                limits.PitchToleranceSource == TrapezoidalToleranceSource.Iso965InsteadOfChart));
            await row.Check(actual[index++]);
        }
        await Assert.That(index).IsEqualTo(actual.Length);
    }

    private static ThreadOracleCell.Number Rounded(double value, int places) =>
        ThreadNumberRounding.TryRoundToEven(value, places, out var rounded) ? new(rounded) :
            throw new InvalidDataException("Catalogue dimensions must be finite.");
}
