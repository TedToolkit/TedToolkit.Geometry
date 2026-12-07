// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ExtentNd in SolidCore's geom/extent1d.rs.

namespace TedToolkit.Geometry;

/// <summary>An immutable box of parameter intervals, one per coordinate.</summary>
public sealed class ParameterBox
{
    private const double ClampTolerance = 1e-12;
    private readonly ParameterInterval[] _intervals;

    /// <summary>Copies the per-coordinate intervals into a parameter box.</summary>
    public ParameterBox(ReadOnlySpan<ParameterInterval> intervals) => _intervals = intervals.ToArray();

    /// <summary>Gets the number of coordinates in the box.</summary>
    public int Dimension => _intervals.Length;

    /// <summary>Gets the interval for a zero-based coordinate index.</summary>
    public ParameterInterval this[int index] => _intervals[index];

    /// <summary>Clamps the nonperiodic coordinates and wraps the periodic coordinates of a parameter vector.</summary>
    /// <param name="values">The source coordinates.</param>
    /// <param name="destination">The output coordinates. Slots corresponding to unbounded intervals are left unchanged.</param>
    /// <param name="periodic">The periodic axes. An empty span treats every axis as nonperiodic.</param>
    /// <param name="clampCounts">Optional per-axis counters. A nonperiodic clamp greater than 1e-12 increments its counter.</param>
    /// <returns>Whether a nonperiodic coordinate moved by more than 1e-12.</returns>
    /// <remarks>Only the first <see cref="Dimension"/> entries of each span participate. The input and output may overlap.</remarks>
    /// <exception cref="ArgumentException">A required span or a nonempty optional span is shorter than the dimension.</exception>
    public bool Clamp(ReadOnlySpan<double> values, Span<double> destination, ReadOnlySpan<bool> periodic = default,
        Span<ulong> clampCounts = default)
    {
        if (values.Length < Dimension)
            throw new ArgumentException("Provide one value per dimension.", nameof(values));
        if (destination.Length < Dimension)
            throw new ArgumentException("Provide one output slot per dimension.", nameof(destination));
        if (!periodic.IsEmpty && periodic.Length < Dimension)
            throw new ArgumentException("Provide one periodic flag per dimension.", nameof(periodic));
        if (!clampCounts.IsEmpty && clampCounts.Length < Dimension)
            throw new ArgumentException("Provide one clamp counter per dimension.", nameof(clampCounts));

        var reversed = values[..Dimension].Overlaps(destination[..Dimension], out var offset) && offset > 0;
        var changed = false;
        for (var i = 0; i < Dimension; i++)
        {
            var index = reversed ? Dimension - 1 - i : i;
            var interval = _intervals[index];
            if (!interval.IsBounded)
                continue;
            var value = values[index];
            if (!periodic.IsEmpty && periodic[index])
            {
                destination[index] = interval.Wrap(value);
                continue;
            }
            var clamped = interval.ClampEncoded(value);
            destination[index] = clamped;
            if (!(Math.Abs(clamped - value) > ClampTolerance))
                continue;
            changed = true;
            if (!clampCounts.IsEmpty)
                clampCounts[index] = unchecked(clampCounts[index] + 1);
        }
        return changed;
    }
}
