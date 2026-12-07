// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from the periodic operations in SMLib's SmExtent1d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct ParameterInterval
{
    /// <summary>Wraps a value using the interval length as the period.</summary>
    public double Wrap(double value)
    {
        var period = Length;
        if (period <= EffectiveZero)
            return value;

        value = Snap(value);
        if (Contains(value) || value + period == value)
            return value;

        // Reduce in one step so a valid value with many periods cannot stall.
        var offset = (value - Min) % period;
        if (offset < 0.0)
            offset += period;
        if (offset == 0.0 && value > Max)
            return Max;
        return Snap(Min + offset);
    }

    /// <summary>Whether the interval length equals the nonzero period to native tolerance.</summary>
    public bool IsClosed(double period) => period != 0.0 && Same(Length, period);

    /// <summary>
    /// Finds the periodic representative and its shortest distances to both endpoints.
    /// A zero period selects ordinary containment. A nonpositive tolerance uses SMLib's default.
    /// </summary>
    public bool ContainsPeriodic(
        double value, double period, out (double Value, double DistanceToMin, double DistanceToMax) match,
        double tolerance = -1.0)
    {
        var tol = tolerance > 0.0 ? tolerance : 1e-4;
        var inside = Contains(value, tol);
        if (inside || period == 0.0)
        {
            match = (value, Math.Abs(value - Min), Math.Abs(value - Max));
            return inside;
        }

        var basePeriod = new ParameterInterval(Min, Min + period);
        var mapped = basePeriod.Contains(value, tol) ? value : basePeriod.Wrap(value);
        inside = mapped > Min - tol && mapped < Max + tol;
        if (!inside && Math.Abs(mapped - basePeriod.Max) <= tol && Math.Abs(mapped - period - Min) <= tol)
        {
            mapped = Min;
            inside = true;
        }

        var representative = inside && (Math.Abs(value - Min) < tol || Math.Abs(value - Max) < tol)
            ? value
            : inside && mapped > Max + tol ? mapped - period : mapped;
        var minimumDistance = mapped - Min;
        var maximumDistance = Math.Abs(Max - mapped);
        match = (representative,
            minimumDistance > period / 2.0 ? period - minimumDistance : minimumDistance,
            maximumDistance > period / 2.0 ? period - maximumDistance : maximumDistance);
        return inside;
    }

    /// <summary>Returns the contained representative or snaps to the nearest periodic endpoint.</summary>
    public double ClampPeriodic(double value, double period, double tolerance = -1.0) =>
        ContainsPeriodic(value, period, out var match, tolerance)
            ? match.Value
            : match.DistanceToMin < match.DistanceToMax ? Min : Max;

    /// <summary>Whether neither interval contains a periodic representative of the other's endpoints.</summary>
    public bool IsDisjointPeriodicFrom(ParameterInterval other, double period, double tolerance = -1.0) =>
        !ContainsPeriodic(other.Min, period, out _, tolerance)
        && !ContainsPeriodic(other.Max, period, out _, tolerance)
        && !other.ContainsPeriodic(Min, period, out _, tolerance)
        && !other.ContainsPeriodic(Max, period, out _, tolerance);

    /// <summary>Checks for a periodic boundary hit and returns the shortest distance to an endpoint.</summary>
    public bool IsOnPeriodicBoundary(
        double value, double period, out double distance, double tolerance = EffectiveZero)
    {
        ContainsPeriodic(value, period, out var match, tolerance);
        distance = Math.Min(match.DistanceToMin, match.DistanceToMax);
        return distance < tolerance;
    }

    /// <summary>
    /// Intersects two intervals in a periodic space. With zero period this returns the
    /// ordinary intersection status and its single result, even if that result is empty.
    /// </summary>
    public bool TryIntersectPeriodic(
        ParameterInterval other, double period, out IReadOnlyList<ParameterInterval> intersections,
        bool splitAtBoundaries = false)
    {
        if (period == 0.0)
        {
            var intersects = TryIntersect(other, out var result);
            intersections = [result];
            return intersects;
        }

        var basePeriod = new ParameterInterval(Min, Min + period);
        var lower = basePeriod.Wrap(other.Min);
        var upper = basePeriod.Wrap(other.Max);
        var isClosed = IsClosed(period);
        var otherIsClosed = other.IsClosed(period);

        if (lower < upper - EffectiveZero)
        {
            var results = new List<ParameterInterval>(2);
            if (Min <= upper + EffectiveZero && Max >= lower - EffectiveZero)
            {
                var min = Math.Max(Min, lower);
                var max = Math.Min(Max, upper);
                results.Add(new ParameterInterval(min, Same(min, max) ? min : max));
            }

            if (!isClosed && !otherIsClosed && Same(upper, Min + period))
                results.Add(new ParameterInterval(Min));
            intersections = results;
        }
        else if (lower > upper + EffectiveZero)
        {
            intersections = isClosed && !splitAtBoundaries ? [other] : IntersectAcrossSeam(lower, upper, isClosed);
        }
        else if (otherIsClosed)
        {
            intersections = splitAtBoundaries && Contains(lower, -EffectiveZero)
                ? [new ParameterInterval(Min, upper), new ParameterInterval(lower, Max)]
                : [this];
        }
        else
        {
            intersections = lower <= Max ? [new ParameterInterval(lower)] : [];
        }

        return true;
    }

    private List<ParameterInterval> IntersectAcrossSeam(double lower, double upper, bool closed)
    {
        var results = new List<ParameterInterval>(2);
        if (Min <= upper + EffectiveZero)
        {
            upper = Math.Max(Min, upper);
            if (!closed || !Same(Min, upper))
                results.Add(new ParameterInterval(Min, Math.Min(Max, upper)));
        }

        if (Max >= lower - EffectiveZero)
        {
            lower = Math.Min(Max, lower);
            if (!closed || !Same(Max, lower))
                results.Add(new ParameterInterval(Math.Max(Min, lower), Max));
        }

        return results;
    }
}
