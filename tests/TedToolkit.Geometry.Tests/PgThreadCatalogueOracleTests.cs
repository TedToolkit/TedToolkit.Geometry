// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays the catalogue rows in solidcore/src/threads/pg/oracle.rs against the pinned database.

using System.Globalization;
using Microsoft.VisualBasic.FileIO;

namespace TedToolkit.Geometry.Tests;

internal sealed class PgThreadCatalogueOracleTests
{
    [Test]
    public async Task Should_match_the_pinned_pg_catalogue_order_and_published_numeric_cells()
    {
        using var parser = new TextFieldParser(Path.Combine(AppContext.BaseDirectory, "Reference", "solidcore-thread-catalogue.csv"));
        parser.SetDelimiters(",");
        var header = parser.ReadFields() ?? throw new InvalidOperationException("The pinned catalogue must have a header.");
        var columns = header.Select((column, index) => (column, index)).ToDictionary(value => value.column, value => value.index);
        var documented = new List<string[]>();
        while (!parser.EndOfData)
        {
            var row = parser.ReadFields() ?? throw new InvalidOperationException("An incomplete catalogue row cannot be compared.");
            if (Cell(row, "item") == "Pg")
                documented.Add(row);
        }

        var sizes = PgThreadCatalogue.GetSizes();
        var listing = ThreadCatalogue.GetEntries(ThreadCatalogueItem.Pg);
        await Assert.That(documented.Count).IsEqualTo(10);
        await Assert.That(sizes.Length).IsEqualTo(documented.Count);
        await Assert.That(listing.Length).IsEqualTo(documented.Count);
        await Assert.That(ThreadCatalogue.TryGetItem("Pg", out var item)).IsTrue();
        await Assert.That(item.Group).IsEqualTo(ThreadCatalogueGroup.Pipe);
        await Assert.That(item.Family).IsEqualTo(ThreadCatalogueFamily.Pg);
        for (var i = 0; i < sizes.Length; i++)
        {
            var row = documented[i];
            var size = sizes[i];
            var dimensions = size.GetBasicDimensions();
            var designation = Cell(row, "designation");
            await Assert.That(designation).IsEqualTo(listing[i].Designation.ToUpperInvariant());
            await Assert.That(PgThreadCatalogue.TryParseDesignation(designation, out var parsed) && parsed == size).IsTrue();
            await Assert.That(size.NumberTenths / 10d).IsEqualTo(Number(row, "nominal"));
            await Assert.That(dimensions.MajorDiameter).IsEqualTo(Number(row, "major_diameter_mm"));
            await Assert.That((double)dimensions.ThreadsPerInch).IsEqualTo(Number(row, "tpi"));
            await Assert.That(dimensions.PitchDiameter).IsEqualTo(Number(row, "pitch_diameter_mm"));
            await Assert.That(dimensions.MinorDiameter).IsEqualTo(Number(row, "minor_diameter_mm"));
            await Assert.That(dimensions.TapDrillDiameter).IsEqualTo(Number(row, "tap_drill_mm"));

            // The CSV retains the publisher's half-up rounded pitch for the TPI band.
            var places = dimensions.ThreadsPerInch switch
            {
                20 => 2,
                18 => 5,
                16 => 3,
                _ => throw new InvalidOperationException("The pinned Pg rows define three pitch bands."),
            };
            var storedPitch = (double)decimal.Round(25.4m / dimensions.ThreadsPerInch, places, MidpointRounding.AwayFromZero);
            await Assert.That(storedPitch).IsEqualTo(Number(row, "pitch_mm"));
            await Assert.That(listing[i].PitchMillimetres).IsEqualTo(dimensions.Pitch);
            await Assert.That(Cell(row, "group")).IsEqualTo("2. Pipe and sealing threads");
            await Assert.That(Cell(row, "source_family")).IsEqualTo("conduit_glands");
            await Assert.That(Cell(row, "series")).IsEqualTo("pg");
            await Assert.That(Cell(row, "dimensions_from")).IsEqualTo("the publisher's table");
            await Assert.That(Cell(row, "tap_drill_from")).IsEqualTo("collected");
            await Assert.That(dimensions.Standing.Dimensions).IsEqualTo(ThreadCatalogueBasis.InferredFromPublishedNumbers);
        }

        string Cell(string[] row, string column) => row[columns[column]];
        double Number(string[] row, string column) => double.Parse(Cell(row, column), CultureInfo.InvariantCulture);
    }
}
