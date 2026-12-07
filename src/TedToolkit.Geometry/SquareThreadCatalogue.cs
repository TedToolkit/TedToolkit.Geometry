// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the inferred square sizes in solidcore/src/threads/square.rs and their catalogue groove.

using System.Collections.Immutable;
using System.Globalization;

namespace TedToolkit.Geometry;

/// <summary>A size in the inferred square-thread list.</summary>
public readonly record struct SquareThreadSize
{
    internal SquareThreadSize(ushort diameterMillimetres, TrapezoidalPitch pitch)
    {
        DiameterMillimetres = diameterMillimetres;
        Pitch = pitch;
    }

    /// <summary>The nominal diameter in whole millimetres.</summary>
    public ushort DiameterMillimetres { get; }

    /// <summary>The middle ISO 2902 pitch adopted by the source table.</summary>
    public TrapezoidalPitch Pitch { get; }

    /// <summary>The usual square thread depth in millimetres, half of the pitch.</summary>
    public double UsualDepth => Pitch.Millimetres / 2;

    /// <summary>Builds a square-flank cutting groove at the usual depth, in millimetres.</summary>
    public ThreadGroove GetGroove(ThreadSide side)
    {
        if (side is not (ThreadSide.External or ThreadSide.Internal))
            throw new ArgumentOutOfRangeException(nameof(side), side, "The thread side is unrecognized.");
        double diameter = DiameterMillimetres;
        var minor = diameter - 2 * UsualDepth;
        var (crest, root) = side == ThreadSide.Internal ? (minor, diameter) : (diameter, minor);
        if (!ThreadGroove.TryCreateParallel(side, 0, 0, crest, diameter - UsualDepth, root, UsualDepth, Pitch.Millimetres, out var groove))
            throw new InvalidOperationException("The square thread size has no cuttable groove.");
        return groove;
    }

    /// <summary>Formats the catalogue designation, such as <c>Sq 22x5</c>.</summary>
    public override string ToString() => DiameterMillimetres == 0 ? string.Empty : FormattableString.Invariant($"Sq {DiameterMillimetres}x{Pitch}");
}

/// <summary>Looks up the square-thread table inferred from sizes in the ISO 2902 plan.</summary>
public static class SquareThreadCatalogue
{
    /// <summary>The reference basis for the inferred sizes.</summary>
    public const string SourceDescription = "one encyclopedia table (en.wikipedia.org), its pitches matched to ISO 2902's general plan";

    private static readonly ImmutableArray<SquareThreadSize> Sizes =
        [.. TrapezoidalThreadCatalogue.Plan
            .Where(line => line.DiameterMillimetres is >= 22 and <= 100 and not (34 or 38 or 42 or 46) && line.GetPitches().Length == 3)
            .Select(line => new SquareThreadSize(line.DiameterMillimetres, line.Middle!.Value))];
    private static readonly Dictionary<ushort, SquareThreadSize> ByDiameter = Sizes.ToDictionary(size => size.DiameterMillimetres);

    /// <summary>Gets all inferred square-thread sizes in increasing diameter order.</summary>
    public static ImmutableArray<SquareThreadSize> GetSizes() => Sizes;

    /// <summary>Looks up the square-thread size at a whole millimetre diameter.</summary>
    public static bool TryFind(ushort diameterMillimetres, out SquareThreadSize size) => ByDiameter.TryGetValue(diameterMillimetres, out size);

    /// <summary>Looks up a diameter and pitch within 0.000000001 millimetre of their table values.</summary>
    public static bool TryFind(double diameterMillimetres, double pitchMillimetres, out SquareThreadSize size)
    {
        size = default;
        if (diameterMillimetres is not (> 0 and <= 1000) || pitchMillimetres is not (> 0 and <= 1000))
            return false;
        var rounded = Math.Round(diameterMillimetres, MidpointRounding.AwayFromZero);
        if (Math.Abs(diameterMillimetres - rounded) > 1e-9 || !TryFind((ushort)rounded, out var candidate) ||
            Math.Abs(candidate.Pitch.Millimetres - pitchMillimetres) > 1e-9)
            return false;
        size = candidate;
        return true;
    }

    /// <summary>Looks up a square thread by <c>Sq</c> designation, with an optional explicit pitch.</summary>
    public static bool TryParseDesignation(string? designation, out SquareThreadSize size)
    {
        size = default;
        if (designation is null)
            return false;
        var compact = string.Concat(designation.Where(character => !char.IsWhiteSpace(character))).AsSpan();
        if (!compact.StartsWith("Sq", StringComparison.OrdinalIgnoreCase))
            return false;
        compact = compact[2..];
        var x = compact.IndexOfAny('x', 'X', '×');
        var diameter = x >= 0 ? compact[..x] : compact;
        if (!TryReadNumber(diameter, out var d) || !TryFind(d, out var candidate))
            return false;
        if (x >= 0 && (!TryReadNumber(compact[(x + 1)..], out var pitch) || pitch * 1000 != candidate.Pitch.Micrometres))
            return false;
        size = candidate;
        return true;
    }

    private static bool TryReadNumber(ReadOnlySpan<char> value, out ushort number)
    {
        number = 0;
        if (value.Length is < 1 or > 3)
            return false;
        foreach (var character in value)
        {
            if (!char.IsAsciiDigit(character))
                return false;
        }
        return ushort.TryParse(value, NumberStyles.None, CultureInfo.InvariantCulture, out number);
    }
}
