// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/path.rs::DashPhase.

namespace TedToolkit.Geometry;

/// <summary>Tracks the dash phase across consecutive pieces of one projected drawing line.</summary>
/// <remarks>
/// Process the pieces in traversal order, using the same drawing units for coordinates, lengths and tolerance.
/// Call <see cref="Reset"/> when the source, visibility or stroke style changes.
/// </remarks>
public sealed class DrawingDashPath
{
    private double _phase;

    /// <summary>Gets the preceding open piece's original endpoint, or null when a new run is required.</summary>
    public Point2d? End { get; private set; }

    /// <summary>Starts an independent dash run.</summary>
    public void Reset()
    {
        End = null;
        _phase = 0;
    }

    /// <summary>Reads the phase at the start of a piece and advances it by the piece's path length.</summary>
    /// <param name="start">The first point in traversal order.</param>
    /// <param name="end">The last point in traversal order.</param>
    /// <param name="closed">Whether the piece starts and finishes an independent run.</param>
    /// <param name="lengths">The nonnegative arc lengths of the piece's segments in traversal order.</param>
    /// <param name="pattern">The nonnegative stroke and gap lengths of one period.</param>
    /// <param name="joinTolerance">The inclusive distance within which consecutive open pieces join.</param>
    /// <param name="sameCell">Whether the previous endpoint and this start share a canonical drawing grid cell.</param>
    /// <param name="phase">The starting offset into the dash pattern, or zero for a new run or a failed advance.</param>
    /// <returns>False for invalid coordinates, lengths or tolerance, a nonpositive period or arithmetic overflow.
    /// Failure clears the run.</returns>
    /// <remarks>A shared cell carries the phase across a seam without changing either endpoint.</remarks>
    public bool TryAdvance(Point2d start, Point2d end, bool closed, ReadOnlySpan<double> lengths,
        ReadOnlySpan<double> pattern, double joinTolerance, bool sameCell, out double phase)
    {
        var previous = End;
        var offset = _phase;
        Reset();
        phase = 0;
        if (!start.IsFinite || !end.IsFinite || !double.IsFinite(joinTolerance) || joinTolerance < 0 ||
            !TrySum(lengths, out var length) || !TrySum(pattern, out var period) || period == 0)
            return false;

        var connected = !closed && previous is { } point && (point.IsWithinDistanceOf(start, joinTolerance) || sameCell);
        var initial = connected ? offset : 0;
        var next = (initial + length) % period;
        if (!double.IsFinite(next))
            return false;

        phase = initial;
        _phase = next;
        End = closed ? null : end;
        return true;
    }

    private static bool TrySum(ReadOnlySpan<double> values, out double sum)
    {
        sum = 0;
        foreach (var value in values)
        {
            if (!double.IsFinite(value) || value < 0)
                return false;
            sum += value;
        }
        return double.IsFinite(sum);
    }
}
