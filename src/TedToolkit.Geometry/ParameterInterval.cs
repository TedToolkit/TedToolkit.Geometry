// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SMLib's SmExtent1d.h and SmExtent1d.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Classifies a parameter against both endpoints of an interval.</summary>
public enum IntervalPointLocation
{
    /// <summary>The parameter is at the minimum endpoint.</summary>
    Start,
    /// <summary>The parameter is in the interior.</summary>
    Inside,
    /// <summary>The parameter is at the maximum endpoint.</summary>
    End,
    /// <summary>The parameter is within tolerance of both endpoints.</summary>
    Both,
    /// <summary>The parameter is outside the interval.</summary>
    Outside,
    /// <summary>The point has yet to be classified.</summary>
    Unknown,
}

/// <summary>Describes which endpoint values represent finite bounds.</summary>
public enum IntervalBoundaryKind
{
    /// <summary>Both endpoints are finite bounds.</summary>
    Bounded,
    /// <summary>Only the maximum endpoint is a finite bound.</summary>
    UnboundedMinimum,
    /// <summary>Only the minimum endpoint is a finite bound.</summary>
    UnboundedMaximum,
    /// <summary>Both endpoints are unbounded.</summary>
    Unbounded,
}

/// <summary>
/// An immutable double-precision SMLib parameter extent.
/// The default value is the initial, empty extent.
/// </summary>
/// <remarks>
/// SMLib reserves the endpoint encodings ±1234567 and ±1111.111 for unbounded
/// limits. The boundary classification and arithmetic preserve those encodings.
/// </remarks>
public readonly partial record struct ParameterInterval
{
    private const double EffectiveZero = 1e-12;
    private const double UnboundedParameter = 1234567.0;
    private const double UnboundedRootParameter = 1111.111;
    private const double InitialMinimum = 1e20;
    private const double InitialMaximum = -1e20;
    private readonly double _min;
    private readonly double _max;
    private readonly bool _initialized;

    /// <summary>Creates an interval from two endpoints, ordering them by value.</summary>
    public ParameterInterval(double first, double second)
        : this(first > second ? second : first, first > second ? first : second, initialized: true)
    {
    }

    /// <summary>Creates an interval whose endpoints both equal <paramref name="value"/>.</summary>
    public ParameterInterval(double value) : this(value, value, initialized: true)
    {
    }

    private ParameterInterval(double min, double max, bool initialized)
    {
        _initialized = initialized;
        _min = min;
        _max = max;
    }

    /// <summary>The initial extent used before any parameter has been included.</summary>
    public static ParameterInterval Empty => default;

    /// <summary>The extent with both boundaries represented by SMLib's unbounded encodings.</summary>
    public static ParameterInterval Unbounded => new(-UnboundedParameter, UnboundedParameter);

    /// <summary>The minimum endpoint, including its native parameter encoding.</summary>
    public double Min => _initialized ? _min : InitialMinimum;

    /// <summary>The maximum endpoint, including its native parameter encoding.</summary>
    public double Max => _initialized ? _max : InitialMaximum;

    /// <summary>The arithmetic midpoint of the endpoints.</summary>
    public double Midpoint => (Min + Max) / 2.0;

    /// <summary>The signed difference between the maximum and minimum endpoints.</summary>
    public double Length => Max - Min;

    /// <summary>The larger absolute endpoint magnitude.</summary>
    public double MaximumMagnitude => Math.Max(Math.Abs(Min), Math.Abs(Max));

    /// <summary>Whether the extent uses the initial endpoint pair.</summary>
    public bool IsInitial => Min == InitialMinimum && Max == InitialMaximum;

    /// <summary>Whether the endpoints denote a negative-length extent.</summary>
    public bool HasNegativeLength => Min > Max;

    /// <summary>The boundedness classification of the two endpoints.</summary>
    public IntervalBoundaryKind BoundaryKind => (IsUnbounded(Min), IsUnbounded(Max)) switch
    {
        (true, true) => IntervalBoundaryKind.Unbounded,
        (true, false) => IntervalBoundaryKind.UnboundedMinimum,
        (false, true) => IntervalBoundaryKind.UnboundedMaximum,
        _ => IntervalBoundaryKind.Bounded,
    };

    /// <summary>Whether both endpoints are bounded.</summary>
    public bool IsBounded => BoundaryKind == IntervalBoundaryKind.Bounded;

    /// <summary>Whether at least one endpoint is bounded.</summary>
    public bool HasBounds => BoundaryKind != IntervalBoundaryKind.Unbounded;

    /// <summary>Includes one additional parameter in the extent.</summary>
    public ParameterInterval Include(double value) => FromEndpoints(Math.Min(Min, value), Math.Max(Max, value));

    /// <summary>Replaces the ordered bounds or returns this interval when the bounds are reversed.</summary>
    public bool TryWithBounds(double min, double max, out ParameterInterval result)
    {
        var valid = !(min > max);
        result = valid ? FromEndpoints(min, max) : this;
        return valid;
    }

    /// <summary>Replaces the minimum bound if it does not exceed the current maximum.</summary>
    public bool TryWithMinimum(double min, out ParameterInterval result) => TryWithBounds(min, Max, out result);

    /// <summary>Replaces the maximum bound if it is not below the current minimum.</summary>
    public bool TryWithMaximum(double max, out ParameterInterval result) => TryWithBounds(Min, max, out result);

    /// <summary>Moves each bounded endpoint outward by the supplied signed distance.</summary>
    public ParameterInterval Expand(double distance) => FromEndpoints(
        IsUnbounded(Min) ? Min : Min - distance, IsUnbounded(Max) ? Max : Max + distance);

    /// <summary>Expands both sides by the signed interval length multiplied by a factor.</summary>
    public ParameterInterval ExpandRelative(double factor) => Expand(Length * factor);

    /// <summary>Scales the bounded endpoints about zero and orders the resulting endpoints.</summary>
    public ParameterInterval Scale(double factor)
    {
        var scaled = ScaleUnordered(factor);
        return new(scaled.Min, scaled.Max);
    }

    internal ParameterInterval ScaleUnordered(double factor) =>
        FromEndpoints(IsUnbounded(Min) ? Min : Min * factor, IsUnbounded(Max) ? Max : Max * factor);

    /// <summary>Negates the endpoints and swaps their positions.</summary>
    public ParameterInterval Negate() => FromEndpoints(-Max, -Min);

    /// <summary>Shifts each bounded endpoint by the supplied offset.</summary>
    public ParameterInterval Translate(double offset) => FromEndpoints(
        IsUnbounded(Min) ? Min : Min + offset, IsUnbounded(Max) ? Max : Max + offset);

    /// <summary>Clamps a value to the interval. The minimum wins when both comparisons apply.</summary>
    public double Clamp(double value) => value < Min ? Min : value > Max ? Max : value;

    internal double ClampEncoded(double value) => value > Max ? Max : value < Min ? Min : value;

    /// <summary>Clamps to the interval and snaps within the endpoint tolerance.</summary>
    public double ClampAndSnap(double value, double tolerance = EffectiveZero) =>
        value < Min + tolerance ? Min : value > Max - tolerance ? Max : value;

    /// <summary>Snaps to an endpoint when strictly within tolerance.</summary>
    public double Snap(double value, double tolerance = EffectiveZero) =>
        value < Min + tolerance && value > Min - tolerance ? Min
        : value < Max + tolerance && value > Max - tolerance ? Max
        : value;

    /// <summary>Maps a normalized parameter linearly, with extrapolation outside zero to one.</summary>
    public double Evaluate(double parameter) => parameter switch
    {
        0.0 => Min,
        1.0 => Max,
        _ => Min + parameter * Length,
    };

    /// <summary>
    /// Inverts the linear mapping. A finite extrapolated parameter can accompany a false
    /// result. A contained value in a zero-length interval produces NaN, as in SMLib.
    /// </summary>
    public bool TryInvert(double value, out double parameter)
    {
        var numerator = value - Min;
        var tooShort = Length < Math.Abs(numerator) * EffectiveZero;
        parameter = tooShort ? double.NaN : numerator / Length;
        return Contains(value) && !tooShort;
    }

    /// <summary>Whether the parameter is on the minimum side of the midpoint, including equality.</summary>
    public bool IsOnMinimumSide(double value) => value <= Midpoint;

    /// <summary>Returns the smallest interval enclosing both extents.</summary>
    public ParameterInterval Union(ParameterInterval other) =>
        FromEndpoints(Math.Min(Min, other.Min), Math.Max(Max, other.Max));

    /// <summary>Returns the shared interval, allowing touching endpoints.</summary>
    public bool TryIntersect(ParameterInterval other, out ParameterInterval result)
    {
        var intersects = !IsDisjointFrom(other);
        result = intersects ? FromEndpoints(Math.Max(Min, other.Min), Math.Min(Max, other.Max)) : Empty;
        return intersects;
    }

    /// <summary>Returns the length spanned by both intervals.</summary>
    public double MaximumDistanceTo(ParameterInterval other) => Union(other).Length;

    /// <summary>Returns the minimum endpoint gap between the intervals, or zero for overlap.</summary>
    public double MinimumDistanceTo(ParameterInterval other) =>
        Min > other.Max ? Min - other.Max : Max < other.Min ? other.Min - Max : 0.0;

    /// <summary>Returns the distance from a parameter to the interval.</summary>
    public double DistanceTo(double value) => value < Min ? Min - value : value > Max ? value - Max : 0.0;

    /// <summary>Whether the intervals are separated according to the SMLib tolerance comparison.</summary>
    public bool IsDisjointFrom(ParameterInterval other, double tolerance = 0.0) =>
        Min > other.Max - tolerance || Max < other.Min + tolerance;

    /// <summary>Whether the intervals satisfy the distinct SMLib overlap predicate.</summary>
    public bool Overlaps(ParameterInterval other, double tolerance = 0.0) =>
        !(Min < other.Max && Max <= other.Min + tolerance
          || other.Min < Max && other.Max <= Min + tolerance);

    /// <summary>Compares both endpoints with the supplied absolute tolerance.</summary>
    public bool HasSameBounds(ParameterInterval other, double tolerance = 0.0) =>
        HasSameBounds(other.Min, other.Max, tolerance);

    /// <summary>Compares the endpoints directly with the supplied absolute tolerance.</summary>
    public bool HasSameBounds(double min, double max, double tolerance = 0.0) =>
        Math.Abs(Min - min) <= tolerance && Math.Abs(Max - max) <= tolerance;

    /// <summary>Applies the native scale-dependent endpoint comparison.</summary>
    public bool IsApproximatelyEqualTo(ParameterInterval other) => Same(Min, other.Min) && Same(Max, other.Max);

    /// <summary>Whether both endpoints lie in the other interval within tolerance.</summary>
    public bool IsContainedBy(ParameterInterval other, double tolerance = 0.0) =>
        other.Min - tolerance <= Min && other.Max + tolerance >= Max;

    /// <summary>Whether the value lies in the closed interval expanded by a signed tolerance.</summary>
    public bool Contains(double value, double tolerance = 0.0) => value >= Min - tolerance && value <= Max + tolerance;

    /// <summary>Whether the value lies in the interval with tolerance relative to the interval length.</summary>
    public bool ContainsRelative(double value, double relativeTolerance)
    {
        var tolerance = relativeTolerance * Length;
        return !(value < Min - tolerance || value > Max + tolerance);
    }

    /// <summary>
    /// Checks for an endpoint strictly within tolerance and returns the opposite endpoint.
    /// When both match, the closest endpoint wins, with a tie going to the maximum.
    /// </summary>
    public bool TryGetOtherBoundary(double value, out double otherBoundary, double tolerance = EffectiveZero)
    {
        var minimumDistance = Math.Abs(value - Min);
        var maximumDistance = Math.Abs(value - Max);
        var nearMinimum = minimumDistance < tolerance;
        var nearMaximum = maximumDistance < tolerance;
        otherBoundary = nearMinimum && (!nearMaximum || minimumDistance < maximumDistance) ? Max : Min;
        return nearMinimum || nearMaximum;
    }

    /// <summary>Classifies the parameter using inclusive endpoint tolerances.</summary>
    public IntervalPointLocation Classify(double value, double tolerance = EffectiveZero)
    {
        var nearMin = Math.Abs(value - Min) <= tolerance;
        var nearMax = Math.Abs(value - Max) <= tolerance;
        return (nearMin, nearMax) switch
        {
            (true, true) => IntervalPointLocation.Both,
            (true, false) => IntervalPointLocation.Start,
            (false, true) => IntervalPointLocation.End,
            _ => Contains(value) ? IntervalPointLocation.Inside : IntervalPointLocation.Outside,
        };
    }

    /// <summary>Whether the minimum equals the maximum to within the supplied tolerance.</summary>
    public bool IsDegenerate(double tolerance = 0.0) =>
        Min >= Max - tolerance && Min <= Max + tolerance;

    /// <summary>Replaces the unbounded encodings with a finite sampling interval.</summary>
    public ParameterInterval ApproximateUnbounded(double center = 0.0, double halfSize = 33.0) => BoundaryKind switch
    {
        IntervalBoundaryKind.UnboundedMinimum when Max < center + halfSize => new(Max - 2.0 * halfSize, Max),
        IntervalBoundaryKind.UnboundedMaximum when Min > center - halfSize => new(Min, Min + 2.0 * halfSize),
        IntervalBoundaryKind.Bounded => this,
        _ => new(center - halfSize, center + halfSize),
    };

    /// <summary>Returns a finite sampling interval and its native extended form.</summary>
    public ParameterInterval ApproximateUnbounded(
        out ParameterInterval extended, double center = 0.0, double halfSize = 33.0)
    {
        return ApproximateUnboundedAxis(center, halfSize, out extended);
    }

    internal ParameterInterval ApproximateUnboundedAxis(double? center, double halfSize, out ParameterInterval expanded)
    {
        // A multidimensional extent with no focus point positions half-spaces at their finite edges.
        var interval = (center, BoundaryKind) switch
        {
            (null, IntervalBoundaryKind.UnboundedMinimum) => FromEndpoints(Max - 2 * halfSize, Max),
            (null, IntervalBoundaryKind.UnboundedMaximum) => FromEndpoints(Min, Min + 2 * halfSize),
            _ => ApproximateUnbounded(center ?? 0, halfSize),
        };
        var padding = halfSize / 12.0;
        expanded = FromEndpoints(
            IsUnbounded(Min) ? interval.Min - padding : interval.Min,
            IsUnbounded(Max) ? interval.Max + padding : interval.Max);
        return interval;
    }

    internal ParameterInterval Ordered() => HasNegativeLength ? new(Min, Max) : this;

    internal static bool IsUnbounded(double value) => Math.Abs(value) is UnboundedParameter or UnboundedRootParameter;

    internal static bool Same(double first, double second) =>
        Math.Abs(first - second) <= EffectiveZero * (1.0 + Math.Max(Math.Abs(first), Math.Abs(second)));

    internal static ParameterInterval FromEndpoints(double min, double max) =>
        min == InitialMinimum && max == InitialMaximum ? Empty : new ParameterInterval(min, max, initialized: true);
}
