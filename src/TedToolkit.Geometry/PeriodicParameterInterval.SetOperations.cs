// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPeriodicExtent1d.h and SmPeriodicExtent1d.cpp, USD BRep v1.0.2.
// The directed span union also follows SolidCore's corrected empty-extent behavior
// in geom/periodic_extent1d.rs::PeriodicExtent1d::add_interval.

namespace TedToolkit.Geometry;

/// <summary>Classifies the native result of intersecting two periodic intervals.</summary>
public enum PeriodicIntervalIntersectionKind
{
    /// <summary>The intervals have no common part.</summary>
    Disjoint,
    /// <summary>The intersection returns one region or an unchanged contained operand.</summary>
    Region,
    /// <summary>The intervals touch at one point.</summary>
    Point,
    /// <summary>The intervals touch at two points.</summary>
    TwoPoints,
    /// <summary>The intersection has two regions.</summary>
    TwoRegions,
    /// <summary>The intersection has a region followed by a point.</summary>
    RegionAndPoint,
}

/// <summary>The ordered pieces returned by a periodic interval set operation.</summary>
public readonly struct PeriodicIntervalPieces
{
    internal PeriodicIntervalPieces(int count, PeriodicParameterInterval first, PeriodicParameterInterval second)
    {
        Count = count;
        First = first;
        Second = second;
    }

    /// <summary>The number of pieces, from zero to two.</summary>
    public int Count { get; }

    /// <summary>The first piece, or an empty interval if there are no pieces.</summary>
    public PeriodicParameterInterval First { get; }

    /// <summary>The second piece, or an empty interval if there are fewer than two pieces.</summary>
    public PeriodicParameterInterval Second { get; }
}

public readonly partial record struct PeriodicParameterInterval
{
    /// <summary>Extends this interval by a directed span that forms a connected interval with it.</summary>
    /// <remarks>The span runs from <paramref name="from"/> to <paramref name="to"/> in the indicated direction.</remarks>
    /// <returns>Whether the span could be added. On failure <paramref name="result"/> retains this interval.</returns>
    public bool TryIncludeInterval(double from, double to, bool forward, out PeriodicParameterInterval result)
    {
        result = this;
        if (!IsInitialized || !IsDomainValue(from, Period, Tolerance) || !IsDomainValue(to, Period, Tolerance))
            return false;
        if (!forward)
            (from, to) = (to, from);

        var tolerance = Tolerance;
        if (IsFullPeriod || (Math.Abs(from) <= tolerance && Math.Abs(to - Period) <= tolerance))
        {
            result = Full(Period);
            return true;
        }
        if (IsEmpty)
        {
            result = new(from, to, Period, full: false);
            return true;
        }

        var start = Start;
        var end = End;
        if (start <= end && from <= to)
        {
            if (to < start - tolerance || from > end + tolerance)
                return false;
            start = Math.Min(start, from);
            end = Math.Max(end, to);
        }
        else if (start > end && from > to)
        {
            start = Math.Min(start, from);
            end = Math.Max(end, to);
            if (start < end - tolerance)
            {
                result = Full(Period);
                return true;
            }
        }
        else
        {
            // The tests below assume the receiver has the non-wrapping endpoints.
            if (start > end)
            {
                (start, from) = (from, start);
                (end, to) = (to, end);
            }

            if (from > end + tolerance && to < start - tolerance)
                return false;
            if (from < end + tolerance && to > start - tolerance)
            {
                result = Full(Period);
                return true;
            }

            if (to < start)
            {
                start = Math.Min(start, from);
                end = to;
            }
            else
            {
                start = from;
                end = Math.Max(end, to);
            }
        }

        result = new(start, end, Period, full: false);
        return true;
    }

    /// <summary>Tests whether this entire arc lies in the other interval.</summary>
    /// <exception cref="ArgumentException">The intervals have different periods beyond the scaled tolerance.</exception>
    public bool IsContainedBy(PeriodicParameterInterval other)
    {
        if (Math.Abs(Period - other.Period) >= Tolerance)
            throw new ArgumentException("The intervals must have the same period.", nameof(other));

        return IsContainedByCore(other);
    }

    /// <summary>Tests whether the two intervals are disjoint using native containment rules.</summary>
    /// <exception cref="ArgumentException">The intervals have different periods.</exception>
    public bool IsDisjointFrom(PeriodicParameterInterval other)
    {
        EnsureSamePeriod(other);
        return IsDisjointFromCore(other);
    }

    /// <summary>Forms a single interval spanning the operands when the union is connected.</summary>
    /// <returns>Whether the union is representable. On failure <paramref name="result"/> is empty.</returns>
    /// <exception cref="ArgumentException">The intervals have different periods.</exception>
    public bool TryUnion(PeriodicParameterInterval other, out PeriodicParameterInterval result)
    {
        EnsureSamePeriod(other);
        if (IsEmpty)
        {
            result = other;
            return true;
        }
        if (other.IsEmpty)
        {
            result = this;
            return true;
        }
        if (IsDisjointFromCore(other))
        {
            result = Clear();
            return false;
        }
        if (IsFullPeriod)
        {
            result = this;
            return true;
        }
        if (other.IsFullPeriod || IsContainedByCore(other))
        {
            result = other;
            return true;
        }
        if (other.IsContainedByCore(this))
        {
            result = this;
            return true;
        }
        if (IsOnBoundary(other.Start) && IsOnBoundary(other.End))
        {
            result = Full(Period);
            return true;
        }

        var candidate = Create(Start, other.End, Period);
        result = candidate.Contains(End) ? candidate : SetBounds(other.Start, End, Period, equalBoundsArePoint: false);
        return true;
    }

    /// <summary>Intersects two intervals, retaining both pieces and the native dimensional classification.</summary>
    /// <returns>Whether the operation found a consistent classification, including a disjoint result.</returns>
    /// <exception cref="ArgumentException">The intervals have different periods.</exception>
    public bool TryIntersect(PeriodicParameterInterval other, out PeriodicIntervalIntersectionKind kind,
        out PeriodicIntervalPieces pieces)
    {
        EnsureSamePeriod(other);
        var empty = EmptyForCurrentPeriod();
        if (IsDisjointFromCore(other))
        {
            kind = PeriodicIntervalIntersectionKind.Disjoint;
            pieces = new(0, empty, empty);
            return true;
        }

        kind = PeriodicIntervalIntersectionKind.Region;
        if (IsFullPeriod)
        {
            pieces = new(1, other, empty);
            return true;
        }
        if (other.IsFullPeriod || IsContainedByCore(other))
        {
            pieces = new(1, this, empty);
            return true;
        }
        if (other.IsContainedByCore(this))
        {
            pieces = new(1, other, empty);
            return true;
        }

        var otherStartOnBoundary = IsOnBoundary(other.Start);
        var otherEndOnBoundary = IsOnBoundary(other.End);
        if (otherStartOnBoundary && otherEndOnBoundary)
        {
            kind = PeriodicIntervalIntersectionKind.TwoPoints;
            pieces = new(2, NormalizeBounds(Start, Start, IsFullPeriod), NormalizeBounds(End, End, IsFullPeriod));
            return true;
        }

        var includesOtherStart = Contains(other.Start);
        var includesOtherEnd = Contains(other.End);
        var otherIncludesStart = other.Contains(Start);
        var otherIncludesEnd = other.Contains(End);
        if (includesOtherStart && includesOtherEnd && otherIncludesStart && otherIncludesEnd)
        {
            var first = Create(Start, other.End, Period);
            var second = Create(other.Start, End, Period);
            kind = otherStartOnBoundary || otherEndOnBoundary
                ? PeriodicIntervalIntersectionKind.RegionAndPoint
                : PeriodicIntervalIntersectionKind.TwoRegions;
            if (otherEndOnBoundary)
                (first, second) = (second, first);
            pieces = new(2, NormalizeBounds(first.Start, first.End, first.IsFullPeriod),
                NormalizeBounds(second.Start, second.End, second.IsFullPeriod));
            return true;
        }

        if (includesOtherStart == includesOtherEnd || otherIncludesStart == otherIncludesEnd ||
            includesOtherStart == otherIncludesStart)
        {
            pieces = new(1, empty, empty);
            return false;
        }

        var candidate = Create(includesOtherStart ? other.Start : Start, includesOtherEnd ? other.End : End, Period);
        if (candidate.Length == 0 || candidate.IsFullPeriod)
        {
            kind = PeriodicIntervalIntersectionKind.Point;
            if (candidate.IsFullPeriod)
                candidate = new(0, 0, Period, full: true);
        }
        pieces = new(1, candidate, empty);
        return true;
    }

    /// <summary>Subtracts the other interval, returning up to two ordered pieces.</summary>
    /// <returns>Whether the intervals overlap. A disjoint subtraction returns this interval as its single piece.</returns>
    /// <exception cref="ArgumentException">The intervals have different periods.</exception>
    public bool TrySubtract(PeriodicParameterInterval other, out PeriodicIntervalPieces pieces)
    {
        EnsureSamePeriod(other);
        var empty = EmptyForCurrentPeriod();
        if (IsDisjointFromCore(other))
        {
            pieces = new(1, this, empty);
            return false;
        }
        if (IsContainedByCore(other))
        {
            pieces = new(0, empty, empty);
            return true;
        }
        if (IsFullPeriod)
        {
            pieces = new(1, other.Complement(), empty);
            return true;
        }

        var isOtherPoint = Math.Abs(other.End - other.Start) <= Tolerance;
        var nearStart = isOtherPoint && (Math.Abs(other.Start - Start) <= Tolerance || Math.Abs(other.End - Start) <= Tolerance);
        var nearEnd = isOtherPoint && (Math.Abs(other.Start - End) <= Tolerance || Math.Abs(other.End - End) <= Tolerance);
        var unwrappedEnd = End + (CrossesSeam ? Period : 0);
        var otherEnd = other.End + (other.CrossesSeam ? other.Period : 0);
        var firstBand = ClassifyUnwrappedEndpoint(other.Start, unwrappedEnd);
        var secondBand = ClassifyUnwrappedEndpoint(otherEnd, unwrappedEnd);
        var original = SetBounds(Start, End, Period, equalBoundsArePoint: true);
        pieces = (firstBand, secondBand) switch
        {
            (0, 0) or (2, 2) => new(1, original, empty),
            (0, 1) or (2, 3) => new(1, SetBounds(nearStart ? Start : other.End, End, Period, equalBoundsArePoint: false), empty),
            (0, 2) => new(0, empty, empty),
            (1, 1) when nearStart || nearEnd => new(1, original, empty),
            (1, 1) => new(2, SetBounds(Start, other.Start, Period, equalBoundsArePoint: true),
                SetBounds(other.End, End, Period, equalBoundsArePoint: true)),
            (1, 2) => new(1, SetBounds(Start, nearEnd ? End : other.Start, Period, equalBoundsArePoint: true), empty),
            (1, 3) => new(1, SetBounds(other.End, other.Start, Period, equalBoundsArePoint: true), empty),
            _ => new(0, empty, empty),
        };
        return true;
    }

    private int ClassifyUnwrappedEndpoint(double value, double unwrappedEnd) =>
        value < Start ? 0 : value < unwrappedEnd ? 1 : value < Start + Period ? 2 : 3;

    private bool IsContainedByCore(PeriodicParameterInterval other)
    {
        if (other.IsFullPeriod)
            return true;
        if (other.IsEmpty)
            return false;
        var tolerance = Tolerance;
        if (CrossesSeam)
            return other.CrossesSeam && End < other.End + tolerance && Start > other.Start - tolerance;
        if (other.CrossesSeam)
        {
            return (Start < other.End + tolerance && End < other.End + tolerance) ||
                   (Start > other.Start - tolerance && End > other.Start - tolerance);
        }
        return other.Contains(Start) && other.Contains(End);
    }

    private bool IsDisjointFromCore(PeriodicParameterInterval other)
    {
        if (IsFullPeriod || other.IsFullPeriod)
            return false;
        if (IsEmpty || other.IsEmpty)
            return true;
        return !other.Contains(Start) && !other.Contains(End) && !Contains(other.Start) && !Contains(other.End) &&
               !other.IsContainedByCore(this);
    }

    private PeriodicParameterInterval EmptyForCurrentPeriod() =>
        IsInitialized ? Empty(Period) : default;

    private void EnsureSamePeriod(PeriodicParameterInterval other)
    {
        if (Period != other.Period)
            throw new ArgumentException("The intervals must have the same period.", nameof(other));
    }
}
