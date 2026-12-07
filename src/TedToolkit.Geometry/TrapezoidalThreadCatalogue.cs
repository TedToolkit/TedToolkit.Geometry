// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ISO 2902 plan and ISO 2904 basic dimensions in solidcore/src/threads/trapezoidal.rs.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A pitch from the ISO 2902 series, stored in exact micrometres.</summary>
public readonly record struct TrapezoidalPitch
{
    private static readonly uint[] PitchMicrometres =
        [1500, 2000, 3000, 4000, 5000, 6000, 7000, 8000, 9000, 10000, 12000, 14000, 16000, 18000, 20000, 22000, 24000, 28000,
         32000, 36000, 40000, 44000];
    private static readonly ImmutableArray<TrapezoidalPitch> Pitches = [.. PitchMicrometres.Select(pitch => new TrapezoidalPitch(pitch))];

    private TrapezoidalPitch(uint micrometres) => Micrometres = micrometres;

    /// <summary>The exact pitch in micrometres.</summary>
    public uint Micrometres { get; }

    /// <summary>The pitch in millimetres.</summary>
    public double Millimetres => Micrometres / 1000.0;

    /// <summary>Gets the ISO 2902 pitches in increasing order.</summary>
    public static ImmutableArray<TrapezoidalPitch> All => Pitches;

    /// <summary>Looks up an exact pitch in micrometres.</summary>
    public static bool TryFromMicrometres(uint micrometres, out TrapezoidalPitch pitch)
    {
        if (Array.BinarySearch(PitchMicrometres, micrometres) >= 0)
        {
            pitch = new(micrometres);
            return true;
        }
        pitch = default;
        return false;
    }

    /// <summary>Looks up an ISO pitch within 0.000000001 millimetre of the supplied pitch.</summary>
    public static bool TryFromMillimetres(double millimetres, out TrapezoidalPitch pitch)
    {
        foreach (var candidate in Pitches)
        {
            if (Math.Abs(candidate.Millimetres - millimetres) <= 1e-9)
            {
                pitch = candidate;
                return true;
            }
        }
        pitch = default;
        return false;
    }

    /// <summary>Formats a pitch in millimetres in invariant notation.</summary>
    public override string ToString() => Millimetres.ToString("0.###", CultureInfo.InvariantCulture);
}

/// <summary>The standard pitch choices at one nominal diameter in the ISO 2902 plan.</summary>
/// <param name="DiameterMillimetres">The nominal diameter in whole millimetres.</param>
/// <param name="Largest">The first pitch column.</param>
/// <param name="Middle">The middle pitch column when present.</param>
/// <param name="Smallest">The last pitch column when present.</param>
public readonly record struct TrapezoidalPlanLine(ushort DiameterMillimetres, TrapezoidalPitch Largest,
    TrapezoidalPitch? Middle, TrapezoidalPitch? Smallest)
{
    /// <summary>Gets the distinct pitches in published column order.</summary>
    public ImmutableArray<TrapezoidalPitch> GetPitches()
    {
        var pitches = ImmutableArray.CreateBuilder<TrapezoidalPitch>(3);
        pitches.Add(Largest);
        if (Middle is { } middle && middle != Largest)
            pitches.Add(middle);
        if (Smallest is { } smallest && smallest != Largest && smallest != Middle)
            pitches.Add(smallest);
        return pitches.ToImmutable();
    }

    /// <summary>The preferred pitch in the plan.</summary>
    public TrapezoidalPitch Preferred => GetPitches() is [_, var middle, _] ? middle : Largest;
}

/// <summary>A listed size from the ISO 2902 general plan.</summary>
public readonly record struct TrapezoidalThreadSize
{
    internal TrapezoidalThreadSize(ushort diameterMillimetres, TrapezoidalPitch pitch)
    {
        DiameterMillimetres = diameterMillimetres;
        Pitch = pitch;
    }

    /// <summary>The nominal major diameter in whole millimetres.</summary>
    public ushort DiameterMillimetres { get; }

    /// <summary>The listed thread pitch.</summary>
    public TrapezoidalPitch Pitch { get; }

    /// <summary>Gets the basic thread diameters in millimetres.</summary>
    public TrapezoidalThreadBasicDimensions GetBasicDimensions() => TrapezoidalThreadGeometry.GetBasicDimensions(DiameterMillimetres, Pitch);

    /// <summary>Gets the classes with supported ISO 2903 tolerance data at this size.</summary>
    public ImmutableArray<TrapezoidalThreadClass> GetAvailableClasses()
    {
        var available = ImmutableArray.CreateBuilder<TrapezoidalThreadClass>();
        foreach (var toleranceClass in Enum.GetValues<TrapezoidalThreadClass>())
        {
            try
            {
                GetClassLimits(toleranceClass);
                available.Add(toleranceClass);
            }
            catch (Exception error) when (error is ArgumentException or KeyNotFoundException or ArithmeticException)
            {
                // Limits are unavailable for this size and class.
            }
        }
        return available.ToImmutable();
    }

    /// <summary>Gets the ISO 2903 limits of size in millimetres.</summary>
    public TrapezoidalThreadClassLimits GetClassLimits(TrapezoidalThreadClass toleranceClass) =>
        TrapezoidalThreadGeometry.GetClassLimits(DiameterMillimetres, Pitch.Millimetres, toleranceClass);

    /// <summary>Builds the basic or class-modelled trapezoidal groove in millimetres.</summary>
    public ThreadGroove GetGroove(ThreadSide side, TrapezoidalThreadClass? toleranceClass = null) =>
        TrapezoidalThreadGeometry.GetGroove(DiameterMillimetres, Pitch, side, toleranceClass);

    /// <summary>Formats the standard designation, such as <c>Tr 40x7</c>.</summary>
    public override string ToString() => DiameterMillimetres == 0 ? string.Empty : FormattableString.Invariant($"Tr {DiameterMillimetres}x{Pitch}");
}

/// <summary>Looks up the ISO 2902 trapezoidal general plan.</summary>
public static class TrapezoidalThreadCatalogue
{
    private static readonly (ushort From, ushort To, ushort Step)[] DiameterRanges = [(8, 12, 1), (14, 52, 2), (55, 200, 5), (210, 300, 10)];
    private static readonly (ushort From, uint Pitch)[] LargestPitches =
    [
        (8, 1500), (9, 2000), (11, 3000), (16, 4000), (22, 8000), (30, 10000), (44, 12000), (55, 14000), (65, 16000),
        (85, 18000), (100, 20000), (115, 22000), (135, 24000), (160, 28000), (185, 32000), (210, 36000), (250, 40000), (290, 44000),
    ];
    private static readonly (ushort From, uint Pitch)[] MiddlePitches =
    [
        (22, 5000), (30, 6000), (38, 7000), (46, 8000), (55, 9000), (65, 10000), (85, 12000), (115, 14000), (150, 16000),
        (180, 18000), (210, 20000), (240, 22000), (270, 24000),
    ];
    private static readonly (ushort From, uint Pitch)[] SmallestPitches =
        [(9, 1500), (11, 2000), (22, 3000), (65, 4000), (115, 6000), (175, 8000), (250, 12000)];

    private static readonly ImmutableArray<TrapezoidalPlanLine> PlanLines = BuildPlan();
    private static readonly Dictionary<ushort, TrapezoidalPlanLine> ByDiameter = PlanLines.ToDictionary(line => line.DiameterMillimetres);
    private static readonly ImmutableArray<TrapezoidalThreadSize> Sizes =
        [.. PlanLines.SelectMany(line => line.GetPitches().Select(pitch => new TrapezoidalThreadSize(line.DiameterMillimetres, pitch)))];

    /// <summary>Gets the plan lines ordered by increasing nominal diameter.</summary>
    public static ImmutableArray<TrapezoidalPlanLine> Plan => PlanLines;

    /// <summary>Gets all listed sizes by diameter and descending pitch.</summary>
    public static ImmutableArray<TrapezoidalThreadSize> GetSizes() => Sizes;

    /// <summary>Looks up the plan line at the supplied whole millimetre diameter.</summary>
    public static bool TryGetPlanLine(ushort diameterMillimetres, out TrapezoidalPlanLine line) => ByDiameter.TryGetValue(diameterMillimetres, out line);

    /// <summary>Looks up an exact diameter and pitch pair in the general plan.</summary>
    public static bool TryFind(ushort diameterMillimetres, TrapezoidalPitch pitch, out TrapezoidalThreadSize size)
    {
        size = default;
        if (!TryGetPlanLine(diameterMillimetres, out var line) || !line.GetPitches().Contains(pitch))
            return false;
        size = new(diameterMillimetres, pitch);
        return true;
    }

    /// <summary>Looks up a plan diameter and pitch, each within 0.000000001 millimetre.</summary>
    public static bool TryFind(double diameterMillimetres, double pitchMillimetres, out TrapezoidalThreadSize size)
    {
        size = default;
        if (diameterMillimetres is not (> 0 and <= 355) || pitchMillimetres is not (> 0 and <= 1000))
            return false;
        var whole = Math.Round(diameterMillimetres, MidpointRounding.AwayFromZero);
        return Math.Abs(diameterMillimetres - whole) <= 1e-9 && TrapezoidalPitch.TryFromMillimetres(pitchMillimetres, out var pitch) &&
            TryFind((ushort)whole, pitch, out size);
    }

    /// <summary>Looks up a designation such as <c>Tr 9x1.5</c>, accepting decimal commas and the multiplication sign.</summary>
    public static bool TryParseDesignation(string? designation, out TrapezoidalThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var compact = string.Concat(designation.Where(character => !char.IsWhiteSpace(character))).AsSpan();
        if (!compact.StartsWith("Tr", StringComparison.OrdinalIgnoreCase))
            return false;
        compact = compact[2..];
        var x = compact.IndexOfAny('x', 'X', '×');
        return x >= 0 && TryReadNumber(compact[..x], out var diameter) && TryReadNumber(compact[(x + 1)..], out var pitch) &&
            TryFind(diameter, pitch, out size);
    }

    private static bool TryReadNumber(ReadOnlySpan<char> text, out double value)
    {
        value = 0;
        if (text.IsEmpty || text.Length > 8 || !char.IsAsciiDigit(text[0]) || !char.IsAsciiDigit(text[^1]))
            return false;
        var invariant = text.ToString().Replace(',', '.');
        return invariant.All(character => char.IsAsciiDigit(character) || character == '.') &&
            double.TryParse(invariant, NumberStyles.AllowDecimalPoint, CultureInfo.InvariantCulture, out value);
    }

    private static ImmutableArray<TrapezoidalPlanLine> BuildPlan()
    {
        var plan = ImmutableArray.CreateBuilder<TrapezoidalPlanLine>();
        foreach (var (from, to, step) in DiameterRanges)
        {
            for (ushort diameter = from; diameter <= to; diameter += step)
            {
                plan.Add(new(diameter, FindPitch(LargestPitches, diameter)!.Value,
                    FindPitch(MiddlePitches, diameter), FindPitch(SmallestPitches, diameter)));
            }
        }
        return plan.ToImmutable();
    }

    private static TrapezoidalPitch? FindPitch((ushort From, uint Pitch)[] changes, ushort diameter)
    {
        var pitch = Array.FindLast(changes, entry => entry.From <= diameter).Pitch;
        return TrapezoidalPitch.TryFromMicrometres(pitch, out var selected) ? selected : null;
    }
}

/// <summary>The ISO 2904 basic diameters of a trapezoidal thread, in millimetres.</summary>
public readonly record struct TrapezoidalThreadBasicDimensions(double MajorDiameter, double Pitch, double CrestClearance,
    double PitchDiameter, double ExternalMinorDiameter, double InternalMinorDiameter, double InternalMajorDiameter);

/// <summary>Computes metric trapezoidal thread geometry.</summary>
public static partial class TrapezoidalThreadGeometry
{
    /// <summary>Gets the ISO clearance step for a finite positive pitch in millimetres.</summary>
    public static double? GetCrestClearance(double pitch) => double.IsFinite(pitch) && pitch > 0 ? GetClearanceMicrometres(pitch) / 1000.0 : null;

    /// <summary>Computes the ISO 2904 basic geometry for a listed or custom diameter and an ISO 2902 pitch.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The diameter is outside the supported interval or the pitch is uninitialized.</exception>
    /// <exception cref="ArgumentException">The pitch and clearance cannot produce a positive external minor diameter.</exception>
    public static TrapezoidalThreadBasicDimensions GetBasicDimensions(double majorDiameter, TrapezoidalPitch pitch)
    {
        if (majorDiameter is not (> 0 and <= 355))
            throw new ArgumentOutOfRangeException(nameof(majorDiameter), majorDiameter, "The nominal diameter must be above zero and at most 355 mm.");
        if (pitch.Micrometres == 0)
            throw new ArgumentOutOfRangeException(nameof(pitch), pitch, "The trapezoidal pitch is uninitialized.");
        var period = pitch.Millimetres;
        var clearanceMicrometres = GetClearanceMicrometres(period);
        var clearance = clearanceMicrometres / 1000.0;
        var least = (pitch.Micrometres + 2 * clearanceMicrometres) / 1000.0;
        var externalMinor = majorDiameter - period - 2 * clearance;
        if (majorDiameter <= least || externalMinor <= 0)
            throw new ArgumentException("The pitch is too coarse to produce a positive external minor diameter.", nameof(pitch));
        return new(majorDiameter, period, clearance, majorDiameter - .5 * period, externalMinor,
            majorDiameter - period, majorDiameter + 2 * clearance);
    }

    /// <summary>Builds a basic or class-modelled 30-degree trapezoidal cutting groove in millimetres.</summary>
    /// <exception cref="ArgumentOutOfRangeException">An input dimension, side or tolerance class is outside its supported domain.</exception>
    /// <exception cref="ArgumentException">The class belongs to the other side or the profile cannot produce a cuttable groove.</exception>
    /// <exception cref="KeyNotFoundException">The class is unavailable for the dimensions.</exception>
    public static ThreadGroove GetGroove(double majorDiameter, TrapezoidalPitch pitch, ThreadSide side, TrapezoidalThreadClass? toleranceClass = null)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
        var dimensions = GetBasicDimensions(majorDiameter, pitch);
        TrapezoidalThreadClassLimits? limits = null;
        if (toleranceClass is { } requested)
        {
            var classSide = TrapezoidalThreadClasses.GetSide(requested);
            try
            {
                limits = GetClassLimits(majorDiameter, pitch.Millimetres, requested);
            }
            catch (Exception error) when (error is ArgumentException or ArithmeticException)
            {
                throw new KeyNotFoundException("The trapezoidal dimensions do not offer this tolerance class.", error);
            }
            if (classSide != side)
                throw new ArgumentException("The tolerance class belongs to the other side of the trapezoidal thread.", nameof(toleranceClass));
        }

        var (crest, root) = side == ThreadSide.Internal
            ? (dimensions.InternalMinorDiameter, dimensions.InternalMajorDiameter)
            : (dimensions.MajorDiameter, dimensions.ExternalMinorDiameter);
        var flank = double.DegreesToRadians(15);
        if (!ThreadGroove.TryCreateParallel(side, flank, flank, crest, dimensions.PitchDiameter, root,
                (majorDiameter - dimensions.InternalMinorDiameter) / 2, dimensions.Pitch, out var groove))
            throw new ArgumentException("The basic trapezoidal profile has insufficient room for its flats.", nameof(pitch));
        if (limits is null)
            return groove;
        if (!groove.TryPlaceParallel(limits.Diameters, dimensions.PitchDiameter, majorDiameter, dimensions.InternalMinorDiameter, 1.0, out var modelled))
            throw new ArgumentException("The midpoint of the class does not produce a cuttable trapezoidal groove.", nameof(toleranceClass));
        return modelled;
    }

    private static uint GetClearanceMicrometres(double pitch) => pitch switch
    {
        <= 1.5 => 150,
        <= 5 => 250,
        <= 12 => 500,
        _ => 1000,
    };
}
