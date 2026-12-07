// SPDX-FileCopyrightText: Copyright (c) 2026 SolidCraft contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the slot placement rules in SolidCraft's crates/sketch/src/pattern.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Sketch;

/// <summary>Specifies a fixed or segment-driven rectangular pattern direction.</summary>
/// <param name="Direction">The unit vector for a fixed direction. Ignored when <paramref name="Segment"/> is supplied.</param>
/// <param name="Segment">The optional zero-based index of the directed reference segment.</param>
public readonly record struct SketchPatternAxis2d(Vector2d Direction, int? Segment = null);

/// <summary>Identifies a copy slot and its transform relative to the original.</summary>
/// <param name="FirstIndex">The first row index or circular slot index.</param>
/// <param name="SecondIndex">The second row index, zero for a circular pattern.</param>
public readonly record struct SketchPatternPlacement2d(int FirstIndex, int SecondIndex)
{
    /// <summary>Gets or initializes the center point index, or minus one for the sketch origin.</summary>
    public int Center { get; init; } = -1;

    /// <summary>Gets or initializes the rotation in radians.</summary>
    public double Angle { get; init; }

    /// <summary>Gets or initializes the translation in sketch coordinates.</summary>
    public Vector2d Offset { get; init; }

    /// <summary>Gets or initializes the first segment-relative contribution.</summary>
    public SketchPatternDirection2d? FirstDirection { get; init; }

    /// <summary>Gets or initializes the second segment-relative contribution.</summary>
    public SketchPatternDirection2d? SecondDirection { get; init; }

    /// <summary>Creates the solver constraint for two corresponding points in the original and this copy.</summary>
    /// <param name="seed">The source point index.</param>
    /// <param name="copy">The instance point index.</param>
    public SketchPatternPoint2d BindPoint(int seed, int copy) => new(seed, copy)
    {
        Center = Center,
        Angle = Angle,
        Offset = Offset,
        FirstDirection = FirstDirection,
        SecondDirection = SecondDirection,
    };
}

/// <summary>Computes the ordered copy placements of planar sketch patterns.</summary>
public static class SketchPatterns2d
{
    // SolidCraft's sweep tolerance is specified in degrees.
    private const double SweepTolerance = 1e-9 * Math.PI / 180;

    /// <summary>Creates copy placements around a sketch point or the origin. Count includes the original.</summary>
    /// <remarks>A partial sweep divides by count minus one, while a full revolution divides by count.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The center index, count, sweep or alignment is invalid.</exception>
    public static ImmutableArray<SketchPatternPlacement2d> Circular(int center, int count, double sweep,
        SketchPatternAlignment2d alignment = SketchPatternAlignment2d.Right, bool reversed = false)
    {
        if (center < -1)
            throw new ArgumentOutOfRangeException(nameof(center));
        SketchPatternRow2d.ValidateCount(count);
        SketchPatternRow2d.ValidateAlignment(alignment);
        var magnitude = Math.Abs(sweep);
        if (!(magnitude > SweepTolerance && magnitude <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(sweep));

        var step = sweep / (Math.Tau - magnitude < SweepTolerance ? count : Math.Max(count - 1, 1));
        var placements = ImmutableArray.CreateBuilder<SketchPatternPlacement2d>(count - 1);
        for (var index = 1; index < count; index++)
            placements.Add(new(index, 0) { Center = center, Angle = step * SketchPatternRow2d.Multiplier(index, alignment, reversed) });
        return placements.MoveToImmutable();
    }

    /// <summary>Creates copy placements along one or two directions. Each row begins with the original.</summary>
    /// <remarks>The second direction defaults to the left normal of the first and follows its segment when applicable.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A direction or offset is invalid, or the pattern exceeds 500 slots.</exception>
    public static ImmutableArray<SketchPatternPlacement2d> Rectangular(SketchPatternRow2d first, SketchPatternAxis2d firstDirection,
        SketchPatternRow2d second = default, SketchPatternAxis2d? secondDirection = null)
    {
        ValidateAxis(firstDirection, nameof(firstDirection));
        if (secondDirection is { } secondary)
            ValidateAxis(secondary, nameof(secondDirection));
        var firstOffsets = first.Offsets;
        var secondOffsets = second.Offsets;
        var count = firstOffsets.Length * secondOffsets.Length;
        SketchPatternRow2d.ValidateCount(count);

        var placements = ImmutableArray.CreateBuilder<SketchPatternPlacement2d>(count - 1);
        for (var firstIndex = 0; firstIndex < firstOffsets.Length; firstIndex++)
        for (var secondIndex = 0; secondIndex < secondOffsets.Length; secondIndex++)
        {
            if (firstIndex == 0 && secondIndex == 0)
                continue;

            var along = firstOffsets[firstIndex];
            var across = secondOffsets[secondIndex];
            var offset = default(Vector2d);
            SketchPatternDirection2d? liveFirst = null;
            SketchPatternDirection2d? liveSecond = null;
            if (firstDirection.Segment is { } firstSegment)
                liveFirst = new(firstSegment, new(along, secondDirection.HasValue ? 0 : across));
            else
            {
                var perpendicular = new Vector2d(-firstDirection.Direction.Y, firstDirection.Direction.X);
                offset = firstDirection.Direction * along + perpendicular * (secondDirection.HasValue ? 0 : across);
            }

            if (secondDirection is { } explicitSecond)
            {
                if (explicitSecond.Segment is { } secondSegment)
                    liveSecond = new(secondSegment, new(across, 0));
                else
                    offset += explicitSecond.Direction * across;
            }

            if (Math.Abs(offset.X) > 1e9 || Math.Abs(offset.Y) > 1e9)
                throw new ArgumentOutOfRangeException(nameof(second), "The combined pattern offset is outside the sketch range.");
            placements.Add(new(firstIndex, secondIndex) { Offset = offset, FirstDirection = liveFirst, SecondDirection = liveSecond });
        }

        return placements.MoveToImmutable();
    }

    private static void ValidateAxis(SketchPatternAxis2d axis, string parameter)
    {
        if (axis.Segment is < 0 || (!axis.Segment.HasValue && !(Math.Abs(axis.Direction.Length - 1) < 1e-6)))
            throw new ArgumentOutOfRangeException(parameter, "A fixed axis needs a unit direction and a live axis needs a segment index.");
    }
}
