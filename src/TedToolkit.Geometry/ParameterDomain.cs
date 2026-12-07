// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmExtentNd.h and SmExtentNd.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Represents a product of parameter intervals with independent periodic axes.</summary>
public sealed class ParameterDomain
{
    private const double EffectiveZero = 1e-12;
    private readonly ParameterInterval[] _intervals;
    private readonly bool[] _periodic;

    /// <summary>Creates a domain from copies of the supplied intervals and periodicities.</summary>
    /// <param name="intervals">The interval for each coordinate.</param>
    /// <param name="periodic">The periodicity of each coordinate. An empty span selects ordinary clamping.</param>
    /// <exception cref="ArgumentException">The periodicities have a different dimension, or an interval has invalid endpoints.</exception>
    public ParameterDomain(ReadOnlySpan<ParameterInterval> intervals, ReadOnlySpan<bool> periodic = default)
    {
        if (!periodic.IsEmpty && periodic.Length != intervals.Length)
            throw new ArgumentException("Periodicities must match the number of intervals.", nameof(periodic));
        foreach (var interval in intervals)
        {
            if (interval.HasNegativeLength || !double.IsFinite(interval.Length))
                throw new ArgumentException("Intervals must have finite, ordered endpoints.", nameof(intervals));
        }

        _intervals = intervals.ToArray();
        _periodic = periodic.ToArray();
    }

    /// <summary>Gets the number of coordinates in the domain.</summary>
    public int Dimension => _intervals.Length;

    /// <summary>Gets the interval for a zero-based coordinate.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The coordinate is outside the domain dimension.</exception>
    public ParameterInterval this[int coordinate]
    {
        get
        {
            ArgumentOutOfRangeException.ThrowIfNegative(coordinate);
            ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(coordinate, Dimension);
            return _intervals[coordinate];
        }
    }

    /// <summary>Returns whether periodic wrapping was requested for the specified coordinate.</summary>
    /// <param name="coordinate">The zero-based coordinate.</param>
    /// <returns>The coordinate's periodicity flag.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The coordinate is outside the domain dimension.</exception>
    public bool IsPeriodic(int coordinate)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(coordinate);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(coordinate, Dimension);
        return _periodic.Length != 0 && _periodic[coordinate];
    }

    /// <summary>Clamps ordinary bounded coordinates and wraps bounded periodic coordinates.</summary>
    /// <param name="parameters">One value per coordinate.</param>
    /// <param name="destination">A buffer with room for every coordinate. It may overlap the input.</param>
    /// <param name="boundaryHits">Optional counters incremented for ordinary clamping larger than <c>1e-12</c>.</param>
    /// <returns>Whether ordinary clamping moved at least one coordinate by more than <c>1e-12</c>.</returns>
    /// <remarks>Coordinates with an unbounded endpoint are copied directly. Periodic wrapping leaves the counters unchanged.</remarks>
    /// <exception cref="ArgumentException">One of the nonempty buffers has an incompatible size.</exception>
    public bool Clamp(ReadOnlySpan<double> parameters, Span<double> destination, Span<int> boundaryHits = default)
    {
        if (parameters.Length != Dimension)
            throw new ArgumentException("Parameters must match the domain dimension.", nameof(parameters));
        if (destination.Length < Dimension)
            throw new ArgumentException("The destination must have room for every coordinate.", nameof(destination));
        if (!boundaryHits.IsEmpty && boundaryHits.Length < Dimension)
            throw new ArgumentException("The counter span must have room for every coordinate.", nameof(boundaryHits));

        parameters.CopyTo(destination);
        var clamped = false;
        for (var axis = 0; axis < Dimension; axis++)
        {
            var interval = _intervals[axis];
            if (!interval.IsBounded)
                continue;

            var value = destination[axis];
            if (_periodic.Length != 0 && _periodic[axis])
            {
                destination[axis] = interval.Wrap(value);
                continue;
            }

            var bounded = interval.Clamp(value);
            destination[axis] = bounded;
            if (Math.Abs(value - bounded) > EffectiveZero)
            {
                clamped = true;
                if (!boundaryHits.IsEmpty)
                    boundaryHits[axis]++;
            }
        }
        return clamped;
    }
}
