// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the catalogue and handbook row rules in solidcore/src/threads/acme/oracle.rs.

using System.Globalization;

namespace TedToolkit.Geometry.Tests;

internal sealed class AcmeThreadOracleTests
{
    [Test]
    [Arguments(ThreadCatalogueItem.Acme, "Acme", "general_purpose")]
    [Arguments(ThreadCatalogueItem.StubAcme, "Stub Acme", "stub")]
    public async Task Catalogue_should_match_the_handbook_family_and_stored_pitch(
        ThreadCatalogueItem item, string itemName, string seriesId)
    {
        var rows = ThreadOracleCsv.Read("solidcore-thread-catalogue.csv").Where(row => row["item"] == itemName).ToArray();
        var listing = ThreadCatalogue.GetEntries(item);
        await Assert.That(rows.Length).IsEqualTo(23);
        await Assert.That(listing.Length).IsEqualTo(rows.Length);
        for (var i = 0; i < rows.Length; ++i)
        {
            var row = rows[i];
            var designation = listing[i].Designation;
            await Assert.That(row["designation"]).IsEqualTo(designation);
            await Assert.That(AcmeThreadCatalogue.TryParseDesignation(designation, out var size)).IsTrue();
            var stub = size.Series == AcmeThreadSeries.Stub;
            var d = Round(size.Nominal.Inches * 25.4, 4);
            var p = Round(25.4 / size.ThreadsPerInch, 6);
            await CheckNumber(row, "major_diameter_mm", d);
            await CheckNumber(row, "pitch_mm", Round(p, 5));
            await CheckNumber(row, "tpi", size.ThreadsPerInch);
            await CheckNumber(row, "pitch_diameter_mm", Round(d - (stub ? .3 : .5) * p, 4));
            await CheckNumber(row, "minor_diameter_mm", Round(d - (stub ? .6 * p : p), 4));
            await Assert.That(row["nominal"]).IsEqualTo(size.FormatNominal());
            await Assert.That(row["series"]).IsEqualTo(seriesId);
            await Assert.That(row["source_family"]).IsEqualTo("acme");
            await Assert.That(row["dimensions_from"]).IsEqualTo("formula");
            await Assert.That(row["group"]).IsEqualTo("3. Power transmission and motion threads");
            await Assert.That(row["class_limits_in"]).IsEqualTo("limits-acme.csv");
            foreach (var key in new[] { "minor_diameter_internal_mm", "root_diameter_external_mm", "major_diameter_internal_mm",
                         "thread_depth_mm", "crest_clearance_mm", "root_radius_external_min_mm", "root_radius_external_max_mm",
                         "pitch_diameter_at_small_end_E0_mm", "effective_thread_length_L2_mm", "thread_height_mm" })
                await Assert.That(row[key]).IsEqualTo(string.Empty).Because($"{designation} {key}");
        }
    }

    [Test]
    public async Task Handbook_should_match_every_class_limit_and_printed_correction_in_table_order()
    {
        var rows = ThreadOracleCsv.Read("solidcore-acme-limits.csv").ToArray();
        await Assert.That(rows.Length).IsEqualTo(386);
        var general = AcmeThreadCatalogue.GetSizes(AcmeThreadSeries.GeneralPurpose);
        var generalFits = general.SelectMany(size => size.GetAvailableClasses().Select(fit => (size, fit))).ToArray();
        var fits = generalFits.Where(pair => !AcmeThreadClasses.IsCentralizing(pair.fit))
            .Concat(generalFits.Where(pair => AcmeThreadClasses.IsCentralizing(pair.fit)))
            .Concat(new[] { AcmeThreadSeries.Stub, AcmeThreadSeries.SanitaryFitting }.SelectMany(series =>
                AcmeThreadCatalogue.GetSizes(series).SelectMany(size => size.GetAvailableClasses().Select(fit => (size, fit)))));
        var i = 0;
        foreach (var (size, fit) in fits)
        foreach (var side in new[] { ThreadSide.External, ThreadSide.Internal })
        {
            var row = rows[i++];
            var limits = size.GetClassLimits(fit, side);
            var inches = limits.Diameters;
            await Assert.That(inches.TryConvertInchesToMillimetres(out var mm)).IsTrue();
            await Assert.That(row["family_id"]).IsEqualTo("acme");
            await Assert.That(row["series"]).IsEqualTo(size.Series switch
            {
                AcmeThreadSeries.GeneralPurpose => "general_purpose", AcmeThreadSeries.Stub => "stub", _ => "sanitary_fitting",
            });
            await Assert.That(row["designation"]).IsEqualTo(size.ToString());
            await Assert.That(row["class"]).IsEqualTo(AcmeThreadClasses.GetName(fit));
            await Assert.That(row["side"]).IsEqualTo(side == ThreadSide.External ? "external" : "internal");
            await Assert.That(row["length_of_engagement_basis"]).IsEqualTo(size.Series == AcmeThreadSeries.Stub
                ? "one class: allowance and pitch diameter tolerance as Acme class 2G" : string.Empty);
            await Assert.That(row["note"]).IsEqualTo(HandbookNote(limits));
            await CheckNumber(row, "allowance_in", limits.Allowance);
            await CheckLimit("major_max", inches.Major.Maximum, mm.Major.Maximum);
            await CheckLimit("major_min", inches.Major.Minimum, mm.Major.Minimum);
            await CheckLimit("pitch_max", inches.Pitch.Maximum, mm.Pitch.Maximum);
            await CheckLimit("pitch_min", inches.Pitch.Minimum, mm.Pitch.Minimum);
            await CheckLimit("minor_max", inches.Minor.Maximum, mm.Minor.Maximum);
            await CheckLimit("minor_min", inches.Minor.Minimum, mm.Minor.Minimum);

            async Task CheckLimit(string key, double? value, double? converted)
            {
                await CheckNumber(row, key + "_in", value);
                await CheckNumber(row, key + "_mm", converted);
            }
        }
        await Assert.That(i).IsEqualTo(rows.Length);
    }

    private static string HandbookNote(AcmeThreadClassLimits limits)
    {
        if (!AcmeThreadClasses.IsCentralizing(limits.ToleranceClass))
            return string.Empty;
        string note;
        if (AcmeThreadClasses.UsesReducedDiameter(limits.ToleranceClass))
        {
            note = "centralizing class made on the basic diameter B = D - 0.025 sqrt(D), below the nominal one; goes only with classes 5C and 6C";
        }
        else
        {
            var external = limits.Side == ThreadSide.External;
            var mates = (external ? AcmeThreadClasses.GetInternalMates(limits.ToleranceClass)
                : AcmeThreadClasses.GetExternalMates(limits.ToleranceClass)).Select(AcmeThreadClasses.GetName).ToArray();
            var names = mates.Length == 1 ? mates[0] : string.Join(", ", mates[..^1]) + " or " + mates[^1];
            note = external ? $"centralizing class; goes with an internal thread of class {names}{(mates.Length == 1 ? " only" : "")}"
                : $"centralizing class; takes an external thread of class {names}";
        }

        // The retained entries of this table concern the external minor minimum. Its
        // two misprinted internal major cells occur together, minimum before maximum.
        foreach (var entry in limits.RetainedValues)
            note += FormattableString.Invariant($"; the {QuantityName(entry.Quantity)} is as the handbook's table prints it; its formulas give {entry.Construction:F4}");
        foreach (var entry in limits.Misprints)
            note += FormattableString.Invariant($"; the handbook's table prints {entry.PrintedValue} for the {QuantityName(entry.Quantity)}, which cannot be meant (it lies below the major diameter of the external thread); its formulas give {entry.Construction:F4}");
        return note;
    }

    private static string QuantityName(AcmeThreadQuantity quantity) => quantity switch
    {
        AcmeThreadQuantity.MajorMinimum => "smallest major diameter", AcmeThreadQuantity.MajorMaximum => "largest major diameter",
        AcmeThreadQuantity.MinorMinimum => "smallest minor diameter", AcmeThreadQuantity.MinorMaximum => "largest minor diameter",
        AcmeThreadQuantity.PitchMinimum => "smallest pitch diameter", AcmeThreadQuantity.PitchMaximum => "largest pitch diameter",
        _ => throw new InvalidDataException("The handbook quantity is unknown."),
    };

    private static async Task CheckNumber(Dictionary<string, string> row, string key, double? value)
    {
        if (value is { } expected)
        {
            var published = double.Parse(row[key], CultureInfo.InvariantCulture);
            await Assert.That(BitConverter.DoubleToInt64Bits(published)).IsEqualTo(BitConverter.DoubleToInt64Bits(expected))
                .Because($"{row["designation"]} {key}: {published:R} versus {expected:R}");
        }
        else
        {
            await Assert.That(row[key]).IsEqualTo(string.Empty).Because($"{row["designation"]} {key}");
        }
    }

    private static double Round(double value, int places) => ThreadNumberRounding.TryRoundToEven(value, places, out var rounded)
        ? rounded : throw new InvalidDataException("The listed Acme dimensions are finite.");
}
