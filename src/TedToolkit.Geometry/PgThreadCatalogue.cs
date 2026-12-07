// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the conduit size list and inferred profile in solidcore/src/threads/pg.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>Basic dimensions of a listed Pg thread, in millimetres.</summary>
/// <param name="MajorDiameter">The major diameter.</param>
/// <param name="Pitch">The exact axial pitch.</param>
/// <param name="ThreadsPerInch">The whole threads-per-inch count.</param>
/// <param name="ThreadDepth">The radial thread depth, rounded to 0.01 mm.</param>
/// <param name="PitchDiameter">The major diameter less the rounded depth.</param>
/// <param name="MinorDiameter">The major diameter less twice the rounded depth.</param>
/// <param name="CrestAndRootRadius">The inferred radius, rounded to 0.01 mm.</param>
/// <param name="TapDrillDiameter">The minor diameter rounded to 0.1 mm.</param>
public readonly record struct PgThreadBasicDimensions(double MajorDiameter, double Pitch, byte ThreadsPerInch, double ThreadDepth,
    double PitchDiameter, double MinorDiameter, double CrestAndRootRadius, double TapDrillDiameter)
{
    /// <summary>The source standing of the supplied sizes and inferred dimensions.</summary>
    public ThreadCatalogueStanding Standing => PgThreadCatalogue.Standing;
}

/// <summary>A listed Pg steel conduit thread. The family offers no tolerance classes.</summary>
public readonly record struct PgThreadSize
{
    internal PgThreadSize(ushort numberTenths, ushort diameterTenths)
    {
        NumberTenths = numberTenths;
        DiameterTenths = diameterTenths;
    }

    /// <summary>The exact designation number times ten, such as 135 for Pg 13.5.</summary>
    public ushort NumberTenths { get; }
    /// <summary>The exact major diameter in units of 0.1 mm.</summary>
    public ushort DiameterTenths { get; }
    /// <summary>The major diameter in millimetres.</summary>
    public double DiameterMillimetres => DiameterTenths / 10.0;
    /// <summary>The threads-per-inch count for this size.</summary>
    public byte ThreadsPerInch => NumberTenths switch { >= 210 => 16, >= 90 => 18, _ => 20 };
    /// <summary>The axial pitch in millimetres.</summary>
    public double PitchMillimetres => 25.4 / ThreadsPerInch;
    /// <summary>The source standing of the size and its basic dimensions.</summary>
    public ThreadCatalogueStanding Standing => PgThreadCatalogue.Standing;

    /// <summary>Gets the thread's rounded depth in units of 0.01 mm.</summary>
    public int GetDepthHundredths() => FactorHundredths(477);

    /// <summary>Gets the basic diameters, depth, crest and root radius, and default tap drill.</summary>
    public PgThreadBasicDimensions GetBasicDimensions()
    {
        if (NumberTenths == 0)
            throw new InvalidOperationException("Select a listed Pg size before evaluating its dimensions.");
        var depth = GetDepthHundredths();
        var major = DiameterTenths * 10;
        var minor = major - 2 * depth;
        return new(DiameterMillimetres, PitchMillimetres, ThreadsPerInch, depth / 100.0, (major - depth) / 100.0, minor / 100.0,
            FactorHundredths(107) / 100.0, ((minor + 5) / 10) / 10.0);
    }

    /// <summary>Gets the catalogue's straight-flank cutting section in millimetres.</summary>
    public ThreadGroove GetGroove(ThreadSide side)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
        var dimensions = GetBasicDimensions();
        var (crest, root) = side == ThreadSide.External ? (dimensions.MajorDiameter, dimensions.MinorDiameter) : (dimensions.MinorDiameter, dimensions.MajorDiameter);
        var flank = double.DegreesToRadians(PgThreadCatalogue.IncludedAngleDegrees / 2);
        var engagement = (dimensions.MajorDiameter - dimensions.MinorDiameter) / 2;
        if (!ThreadGroove.TryCreateParallel(side, flank, flank, crest, dimensions.PitchDiameter, root, engagement, dimensions.Pitch, out var groove))
            throw new InvalidOperationException("The Pg basic form has no cuttable groove.");
        return groove;
    }

    /// <summary>Formats a designation such as <c>Pg 13.5</c>.</summary>
    public override string ToString() => NumberTenths == 0 ? string.Empty :
        "Pg " + (NumberTenths / 10m).ToString("0.#", CultureInfo.InvariantCulture);

    private int FactorHundredths(int factor)
    {
        var denominator = 100 * ThreadsPerInch;
        return (factor * 254 * 2 + denominator) / (denominator * 2);
    }
}

/// <summary>Looks up the ten Pg steel conduit sizes and the source information for their inferred profile.</summary>
public static class PgThreadCatalogue
{
    /// <summary>The included flank angle in degrees.</summary>
    public const double IncludedAngleDegrees = 80;

    /// <summary>The half-open interval of depth factors consistent with the published dimensions.</summary>
    public static (double MinimumInclusive, double MaximumExclusive) DepthFactorInterval => (121.0 / 254, 243.0 / 508);

    /// <summary>The source standing of the listed sizes and inferred dimensions.</summary>
    public static ThreadCatalogueStanding Standing { get; } = new(ThreadCatalogueBasis.SuppliedSizeList, ThreadCatalogueBasis.InferredFromPublishedNumbers,
        "publishers' tables (gewinde-normen.de, heyco.com, norres.com); DIN 40430 itself was not read");

    private static readonly ImmutableArray<PgThreadSize> Sizes =
        [new(70, 125), new(90, 152), new(110, 186), new(135, 204), new(160, 225), new(210, 283), new(290, 370), new(360, 470), new(420, 540), new(480, 593)];

    /// <summary>Gets the ten listed sizes in order of designation number.</summary>
    public static ImmutableArray<PgThreadSize> GetSizes() => Sizes;

    /// <summary>Finds a size by its exact designation number times ten.</summary>
    public static bool TryFind(ushort numberTenths, out PgThreadSize size)
    {
        foreach (var candidate in Sizes)
        {
            if (candidate.NumberTenths != numberTenths)
                continue;
            size = candidate;
            return true;
        }
        size = default;
        return false;
    }

    /// <summary>Finds a size within 0.000000001 of the listed diameter in millimetres and its threads-per-inch count.</summary>
    public static bool TryFind(double diameterMillimetres, double threadsPerInch, out PgThreadSize size)
    {
        size = default;
        if (diameterMillimetres is not (> 0 and <= 1000) || threadsPerInch is not (> 0 and <= 1000))
            return false;
        foreach (var candidate in Sizes)
        {
            if (Math.Abs(candidate.DiameterMillimetres - diameterMillimetres) > 1e-9 || Math.Abs(candidate.ThreadsPerInch - threadsPerInch) > 1e-9)
                continue;
            size = candidate;
            return true;
        }
        return false;
    }

    /// <summary>Finds a <c>Pg</c> designation with an optional decimal digit, ignoring case and spaces.</summary>
    public static bool TryParseDesignation(string? value, out PgThreadSize size)
    {
        size = default;
        var text = ThreadCatalogueParsing.Compact(value).AsSpan();
        if (!text.StartsWith("pg", StringComparison.OrdinalIgnoreCase))
            return false;
        text = text[2..];
        var separator = text.IndexOfAny('.', ',');
        var wholeText = separator < 0 ? text : text[..separator];
        if (!ThreadCatalogueParsing.TryReadDigits(wholeText, 2, out var whole))
            return false;
        ushort tenth = 0;
        if (separator >= 0 && !ThreadCatalogueParsing.TryReadDigits(text[(separator + 1)..], 1, out tenth))
            return false;
        return TryFind((ushort)(whole * 10 + tenth), out size);
    }
}
