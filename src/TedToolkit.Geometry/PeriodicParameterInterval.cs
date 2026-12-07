// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPeriodicExtent1d.h and SmPeriodicExtent1d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>
/// An immutable, directed parameter interval on a periodic domain from zero to <see cref="Period"/>.
/// The default value is an uninitialized empty interval.
/// </summary>
/// <remarks>
/// Endpoints are ordered along the direction of traversal. A start greater than the end
/// indicates that traversal passes through the seam. Zero and the period name the same seam.
/// </remarks>
public readonly partial record struct PeriodicParameterInterval
{
    private const double EffectiveZero = 1e-12;
    private const double EmptyStart = 1e20;
    private const double EmptyEnd = -1e20;
    private readonly double _start;
    private readonly double _end;

    /// <summary>Creates an interval with both endpoints in the given positive, finite period.</summary>
    /// <remarks>Equal endpoints form a point. Bounds near zero and the period form a full interval.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The period or either endpoint is out of range.</exception>
    public PeriodicParameterInterval(double start, double end, double period)
    {
        ValidatePeriod(period);
        if (!IsDomainValue(start, period))
            throw new ArgumentOutOfRangeException(nameof(start));
        if (!IsDomainValue(end, period))
            throw new ArgumentOutOfRangeException(nameof(end));

        this = Create(start, end, period);
    }

    private PeriodicParameterInterval(double start, double end, double period, bool full)
    {
        _start = start;
        _end = end;
        Period = period;
        IsFullPeriod = full;
    }

    /// <summary>Creates an empty interval on a positive, finite period.</summary>
    public static PeriodicParameterInterval Empty(double period)
    {
        ValidatePeriod(period);
        return new(EmptyStart, EmptyEnd, period, full: false);
    }

    /// <summary>Creates an interval spanning the entire positive, finite period.</summary>
    public static PeriodicParameterInterval Full(double period)
    {
        ValidatePeriod(period);
        return new(0, period, period, full: true);
    }

    /// <summary>The period, or zero on an uninitialized value.</summary>
    public double Period { get; }

    /// <summary>The directed start, or the native empty encoding on an empty interval.</summary>
    public double Start => IsInitialized ? _start : EmptyStart;

    /// <summary>The directed end, or the native empty encoding on an empty interval.</summary>
    public double End => IsInitialized ? _end : EmptyEnd;

    /// <summary>Whether a period has been assigned.</summary>
    public bool IsInitialized => Period > 0;

    /// <summary>Whether the endpoints use the native empty encoding.</summary>
    public bool IsEmpty => Start == EmptyStart && End == EmptyEnd;

    /// <summary>Whether the interval carries the full-period flag.</summary>
    public bool IsFullPeriod { get; }

    /// <summary>Whether the end precedes the start in the primary period. Also true for the empty encoding.</summary>
    public bool CrossesSeam => End < Start;

    /// <summary>Whether the endpoints fit within the period, or encode an empty interval.</summary>
    public bool IsValid => IsInitialized &&
                           (IsEmpty || (IsDomainValue(Start, Period, Tolerance) && IsDomainValue(End, Period, Tolerance)));

    /// <summary>Whether the interval represents a point, including a point at the seam.</summary>
    public bool IsPoint =>
        !IsEmpty && (Math.Abs(End - Start) <= Tolerance ||
                     (!IsFullPeriod && Math.Abs(Math.Abs(End - Start) - Period) <= Tolerance));

    /// <summary>Whether the interval represents a portion of the period with nonzero length.</summary>
    public bool IsRegion => !IsEmpty && !IsPoint && !IsFullPeriod;

    /// <summary>The length along the direction of traversal, with tiny lengths snapped to zero.</summary>
    public double Length
    {
        get
        {
            if (IsFullPeriod)
                return Period;
            if (IsEmpty)
                return 0;

            var length = End - Start;
            if (Math.Abs(length) < Tolerance)
                return 0;
            if (length < 0)
                length += Period;
            return Math.Abs(length) < Tolerance ? 0 : length;
        }
    }

    /// <summary>The midpoint along the arc, or zero for an empty interval.</summary>
    public double Midpoint
    {
        get
        {
            if (IsEmpty)
                return 0;
            var sum = Start + End;
            var correction = CrossesSeam ? (sum < Period ? Period / 2 : -Period / 2) : 0;
            return sum / 2 + correction;
        }
    }

    private double Tolerance => ScaledZero(Period);

    /// <summary>Clears the endpoints, preserving the configured period and the native full-period flag.</summary>
    public PeriodicParameterInterval Clear() =>
        IsInitialized ? new(EmptyStart, EmptyEnd, Period, IsFullPeriod) : this;

    /// <summary>Sets the native full-period flag when requested, preserving both endpoint encodings.</summary>
    public PeriodicParameterInterval WithFullPeriodFlag(bool fullPeriod) =>
        fullPeriod && IsInitialized ? new(Start, End, Period, full: true) : this;

    /// <summary>Replaces the endpoints and optionally the period.</summary>
    /// <remarks>Approximately equal endpoints imply the full period unless <paramref name="equalBoundsArePoint"/> is true.</remarks>
    /// <returns>Whether the inputs are valid. On failure <paramref name="result"/> retains this interval.</returns>
    public bool TryWithBounds(double start, double end, out PeriodicParameterInterval result,
        double? period = null, bool equalBoundsArePoint = false)
    {
        var newPeriod = period ?? Period;
        if (!IsValidPeriod(newPeriod) || !IsDomainValue(start, newPeriod) || !IsDomainValue(end, newPeriod))
        {
            result = this;
            return false;
        }

        result = SetBounds(start, end, newPeriod, equalBoundsArePoint);
        return true;
    }

    /// <summary>Tests a primary-period value for membership using the SMLib endpoint tolerance.</summary>
    public bool Contains(double value)
    {
        if (IsFullPeriod)
            return true;
        if (IsEmpty)
            return false;
        if (Math.Abs(Start - End) < Tolerance)
            return Math.Abs(Start - value) < Tolerance || Math.Abs(End - value) < Tolerance;
        return CrossesSeam
            ? value > Start + Tolerance || value < End + Tolerance
            : value > Start - Tolerance && value < End + Tolerance;
    }

    /// <summary>Tests for either boundary, treating zero and the period as the same seam.</summary>
    /// <remarks>The tolerance is at least the scaled numeric tolerance of the period.</remarks>
    public bool IsOnBoundary(double value, double tolerance = EffectiveZero)
    {
        if (IsEmpty || IsFullPeriod)
            return false;

        tolerance = Math.Max(tolerance, Tolerance);
        return Math.Abs(value - Start) < tolerance || Math.Abs(value - End) < tolerance ||
               (IsNearSeam(value, tolerance) &&
                (Start < tolerance || Math.Abs(Period - Start) < tolerance ||
                 End < tolerance || Math.Abs(Period - End) < tolerance));
    }

    /// <summary>Compares the period and encoded endpoints using relative SMLib tolerances.</summary>
    public bool IsApproximatelyEqualTo(PeriodicParameterInterval other) =>
        IsFullPeriod == other.IsFullPeriod &&
        AreClose(Period, other.Period) && AreClose(Start, other.Start) && AreClose(End, other.End);

    /// <summary>Snaps to either seam endpoint and shifts by at most one period into the primary domain.</summary>
    /// <remarks>Returns zero for an empty interval. Values more than one period away may remain outside the domain.</remarks>
    public double NormalizeValue(double value)
    {
        if (IsEmpty)
            return 0;
        if (Math.Abs(value) < Tolerance)
            value = 0;
        else if (Math.Abs(value - Period) < Tolerance)
            value = Period;

        return value < 0 ? value + Period : value > Period ? value - Period : value;
    }

    /// <summary>Evaluates a normalized traversal parameter from zero to one.</summary>
    /// <remarks>A seam reached along a nonzero arc evaluates to zero. A zero-length value returns its encoded start.</remarks>
    public double Evaluate(double parameter)
    {
        if (Length == 0)
            return Start;
        if (IsEmpty)
            return 0;
        var correction = Start < End ? 0 : Period;
        var result = NormalizeValue(Start + parameter * (End + correction - Start));
        return result == Period ? 0 : result;
    }

    /// <summary>Selects the start side for one-sided evaluation at a discontinuity.</summary>
    public bool IsOnStartSide(double value) =>
        IsFullPeriod || IsEmpty || value <= (Start + End - (CrossesSeam ? Period : 0)) / 2;

    /// <summary>Reflects an interval into a coordinate system with the opposite reference direction.</summary>
    public PeriodicParameterInterval Reverse() =>
        IsFullPeriod || IsEmpty ? this : NormalizeBounds(NormalizeValue(-End), NormalizeValue(-Start), full: false);

    /// <summary>Returns the arc complementary to this interval.</summary>
    public PeriodicParameterInterval Complement()
    {
        if (!IsInitialized)
            return this;
        if (IsEmpty || (!IsFullPeriod && Math.Abs(End - Start) <= Tolerance))
            return Full(Period);
        return IsFullPeriod ? Empty(Period) : new(End, Start, Period, full: false);
    }

    /// <summary>Shifts both endpoints by a signed distance using the native one-period normalization.</summary>
    public PeriodicParameterInterval Translate(double distance) =>
        IsEmpty ? this : NormalizeBounds(NormalizeValue(Start + distance), NormalizeValue(End + distance), IsFullPeriod);

    /// <summary>Expands the interval by a nonnegative distance according to the native seam conventions.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The distance is negative or nonfinite.</exception>
    public PeriodicParameterInterval Expand(double distance)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(distance);
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
        if (!IsInitialized)
            return this;

        var interval = IsEmpty ? new PeriodicParameterInterval(Period - distance, distance, Period, IsFullPeriod) : this;
        var start = interval.Start - distance;
        if (interval.Contains(start))
            return new(0, Period, Period, interval.IsFullPeriod);

        return NormalizeBounds(interval.NormalizeValue(start), interval.NormalizeValue(interval.End + distance), interval.IsFullPeriod);
    }

    /// <summary>Extends the selected endpoint to include a primary-period value.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The value is outside the primary period.</exception>
    public PeriodicParameterInterval Include(double value, bool forward)
    {
        if (!IsInitialized)
            throw new InvalidOperationException("The interval needs a period.");
        if (!IsDomainValue(value, Period))
            throw new ArgumentOutOfRangeException(nameof(value));
        if (Contains(value))
            return this;
        if (IsEmpty)
            return new(value, value, Period, full: false);

        var start = forward ? Start : value;
        var end = forward
            ? (Math.Abs(value) <= Tolerance ? Period : value)
            : (Math.Abs(value - Period) <= Tolerance ? 0 : End);
        return Create(start, end, Period);
    }

    private PeriodicParameterInterval NormalizeBounds(double start, double end, bool full)
    {
        full |= Math.Abs(Period - (end - start)) < Tolerance;
        var endAtStartSeam = Math.Abs(end) < Tolerance;
        if (Math.Abs(start - Period) < Tolerance)
        {
            endAtStartSeam |= new PeriodicParameterInterval(start, end, Period, full).Length == 0;
            start = 0;
        }
        return new(start, endAtStartSeam ? Period : end, Period, full);
    }

    private static PeriodicParameterInterval Create(double start, double end, double period) =>
        Math.Abs(period - (end - start)) < ScaledZero(period)
            ? new(0, period, period, full: true)
            : new(start, end, period, full: false);

    private static PeriodicParameterInterval SetBounds(double start, double end, double period, bool equalBoundsArePoint)
    {
        var length = Math.Abs(end - start);
        var tolerance = ScaledZero(period);
        if (length < tolerance)
            return equalBoundsArePoint ? new(start, end, period, full: false) : Full(period);
        return new(start, end, period, period - length < tolerance);
    }

    private static double ScaledZero(double value) => EffectiveZero * (1 + Math.Abs(value));

    private static bool AreClose(double a, double b) => Math.Abs(a - b) <= Math.Max(ScaledZero(a), ScaledZero(b));

    private bool IsNearSeam(double value, double tolerance) => Math.Abs(value) < tolerance || Math.Abs(value - Period) < tolerance;

    private static bool IsDomainValue(double value, double period, double tolerance = 0) =>
        value + tolerance >= 0 && value - tolerance <= period;

    private static bool IsValidPeriod(double period) => period > 0 && double.IsFinite(period);

    private static void ValidatePeriod(double period)
    {
        if (!IsValidPeriod(period))
            throw new ArgumentOutOfRangeException(nameof(period));
    }
}
