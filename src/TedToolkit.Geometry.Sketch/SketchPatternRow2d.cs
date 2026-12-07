// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the evaluated pattern rows in SolidCraft's crates/doc/src/eval.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Specifies how a pattern places its slots relative to the original.</summary>
public enum SketchPatternAlignment2d
{
    /// <summary>Places each copy farther in the positive direction.</summary>
    Right,
    /// <summary>Places each copy farther in the negative direction.</summary>
    Left,
    /// <summary>Alternates positive and negative copies around the original.</summary>
    Center,
}

/// <summary>Stores evaluated distances from the original along one pattern direction.</summary>
public readonly struct SketchPatternRow2d
{
    // A pattern keeps slot zero for its original.
    internal const int MaximumCount = 500;
    private const double MaximumDistance = 1e9;
    private readonly ImmutableArray<double> _offsets;

    private SketchPatternRow2d(ImmutableArray<double> offsets) => _offsets = offsets;

    /// <summary>Gets the signed offsets in slot order with the original first. The default row has one slot at zero.</summary>
    public ImmutableArray<double> Offsets => _offsets.IsDefault ? [0d] : _offsets;

    /// <summary>Creates a row from already evaluated offsets, with slot zero at the original.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The offsets are empty, exceed 500, start away from zero or lie outside the sketch range.</exception>
    public static SketchPatternRow2d FromOffsets(ReadOnlySpan<double> offsets)
    {
        if (offsets.Length is < 1 or > MaximumCount || offsets[0] != 0)
            throw new ArgumentOutOfRangeException(nameof(offsets), "A row needs one to 500 offsets starting at zero.");
        foreach (var offset in offsets)
            if (!(Math.Abs(offset) <= MaximumDistance))
                throw new ArgumentOutOfRangeException(nameof(offsets), "A row offset is outside the supported range.");

        return new(ImmutableArray.Create(offsets));
    }

    /// <summary>Creates a row of the supplied count and uniform spacing.</summary>
    /// <exception cref="ArgumentOutOfRangeException">A count, spacing, alignment or resulting offset is invalid.</exception>
    public static SketchPatternRow2d FromCountAndSpacing(int count, double spacing,
        SketchPatternAlignment2d alignment = SketchPatternAlignment2d.Right, bool reversed = false)
    {
        ValidateCount(count);
        ValidateAlignment(alignment);
        if (!(Math.Abs(spacing) <= MaximumDistance))
            throw new ArgumentOutOfRangeException(nameof(spacing));

        var offsets = new double[count];
        for (var index = 1; index < count; index++)
            offsets[index] = spacing * Multiplier(index, alignment, reversed);
        return FromOffsets(offsets);
    }

    /// <summary>Creates a uniform row spanning the supplied total extent.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The count, extent or alignment is invalid.</exception>
    public static SketchPatternRow2d FromCountAndExtent(int count, double extent,
        SketchPatternAlignment2d alignment = SketchPatternAlignment2d.Right, bool reversed = false)
    {
        PositiveDistance(extent, nameof(extent));
        return FromCountAndSpacing(count, count > 1 ? extent / (count - 1) : 0, alignment, reversed);
    }

    /// <summary>Places as many evenly spaced copies as fit in the extent, with optional copies at the exact outer limit.</summary>
    /// <remarks>A centered row fills half the extent on each side.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The distances or alignment are invalid, or the row would contain more than 500 slots.</exception>
    public static SketchPatternRow2d FromSpacingAndExtent(double spacing, double extent,
        SketchPatternAlignment2d alignment = SketchPatternAlignment2d.Right, bool reversed = false, bool copyAtEnd = false)
    {
        ValidateAlignment(alignment);
        PositiveDistance(spacing, nameof(spacing));
        PositiveDistance(extent, nameof(extent));
        var sides = alignment == SketchPatternAlignment2d.Center ? 2 : 1;
        var reach = extent / sides;
        var tolerance = 1e-9 * Math.Max(extent, 1);
        var gaps = Math.Floor((reach + tolerance) / spacing);
        if (gaps < 1 || gaps * sides >= MaximumCount)
            throw new ArgumentOutOfRangeException(nameof(spacing), "The spacing must form a valid row within the extent.");

        var filled = 1 + (int)gaps * sides;
        if (!copyAtEnd || reach - gaps * spacing <= tolerance)
            return FromCountAndSpacing(filled, spacing, alignment, reversed);

        ValidateCount(filled + sides);
        var offsets = new double[filled + sides];
        for (var index = 1; index < filled; index++)
            offsets[index] = spacing * Multiplier(index, alignment, reversed);
        for (var index = filled; index < offsets.Length; index++)
            offsets[index] = reach * Math.Sign(Multiplier(index, alignment, reversed));
        return FromOffsets(offsets);
    }

    /// <summary>Cycles through the supplied gaps going out from the original on each populated side.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The gaps, count, alignment or resulting offsets are invalid.</exception>
    public static SketchPatternRow2d FromGapList(int count, ReadOnlySpan<double> gaps,
        SketchPatternAlignment2d alignment = SketchPatternAlignment2d.Right, bool reversed = false)
    {
        ValidateCount(count);
        ValidateAlignment(alignment);
        if (gaps.Length is < 1 or > MaximumCount)
            throw new ArgumentOutOfRangeException(nameof(gaps));
        foreach (var gap in gaps)
            PositiveDistance(gap, nameof(gaps));

        var reach = new double[count];
        var offsets = new double[count];
        for (var index = 1; index < count; index++)
        {
            reach[index] = reach[index - 1] + gaps[(index - 1) % gaps.Length];
            var slot = Multiplier(index, alignment, reversed);
            offsets[index] = reach[Math.Abs(slot)] * Math.Sign(slot);
        }

        return FromOffsets(offsets);
    }

    internal static int Multiplier(int index, SketchPatternAlignment2d alignment, bool reversed)
    {
        var slot = alignment switch
        {
            SketchPatternAlignment2d.Left => -index,
            SketchPatternAlignment2d.Center => index % 2 == 0 ? -(index / 2) : (index + 1) / 2,
            _ => index,
        };
        return reversed ? -slot : slot;
    }

    internal static void ValidateCount(int count)
    {
        if (count is < 1 or > MaximumCount)
            throw new ArgumentOutOfRangeException(nameof(count), "The count must be between one and 500.");
    }

    internal static void ValidateAlignment(SketchPatternAlignment2d alignment)
    {
        if ((uint)alignment > (uint)SketchPatternAlignment2d.Center)
            throw new ArgumentOutOfRangeException(nameof(alignment));
    }

    private static void PositiveDistance(double value, string parameter)
    {
        if (!(value > 0 && value < MaximumDistance))
            throw new ArgumentOutOfRangeException(parameter, "The distance must be positive and inside the sketch range.");
    }
}
