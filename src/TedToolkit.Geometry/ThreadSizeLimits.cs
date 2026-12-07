// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the diameter limit validation in solidcore/src/threads/types.rs.

namespace TedToolkit.Geometry;

/// <summary>A diameter's lower and upper limit. Either bound can be absent.</summary>
public readonly record struct ThreadDiameterLimits(double? Minimum = null, double? Maximum = null)
{
    internal double? LeastGiven => Minimum ?? Maximum;
    internal double? GreatestGiven => Maximum ?? Minimum;
}

/// <summary>Identifies the first geometric check that a set of thread diameter limits fails.</summary>
public enum ThreadSizeLimitIssue
{
    /// <summary>The supplied limits describe ordered diameter ranges.</summary>
    None,
    /// <summary>All the diameter limits are absent.</summary>
    NoLimits,
    /// <summary>A supplied diameter limit is nonpositive or nonfinite.</summary>
    InvalidDiameter,
    /// <summary>A diameter's maximum is below its minimum.</summary>
    InvertedBounds,
    /// <summary>Two diameter ranges overlap or touch.</summary>
    DiametersOutOfOrder,
}

/// <summary>Diameter limits for the major, pitch and minor diameters of one side of a thread.</summary>
/// <remarks>All supplied bounds use the same length unit. Some thread families leave one or more limits absent.</remarks>
public readonly record struct ThreadSizeLimits(ThreadDiameterLimits Major, ThreadDiameterLimits Pitch, ThreadDiameterLimits Minor)
{
    /// <summary>Checks the supplied limits for finite positive values and strictly ordered diameters.</summary>
    public ThreadSizeLimitIssue GetIssue()
    {
        if (Major.LeastGiven is null && Pitch.LeastGiven is null && Minor.LeastGiven is null)
            return ThreadSizeLimitIssue.NoLimits;
        if (!HasValidDiameters(Major) || !HasValidDiameters(Pitch) || !HasValidDiameters(Minor))
            return ThreadSizeLimitIssue.InvalidDiameter;
        if (Major.Maximum < Major.Minimum || Pitch.Maximum < Pitch.Minimum || Minor.Maximum < Minor.Minimum)
            return ThreadSizeLimitIssue.InvertedBounds;
        if (OutOfOrder(Minor, Pitch) || OutOfOrder(Pitch, Major) || OutOfOrder(Minor, Major))
            return ThreadSizeLimitIssue.DiametersOutOfOrder;
        return ThreadSizeLimitIssue.None;
    }

    /// <summary>Converts limits expressed in inches to the millimetre values that thread limit tables print.</summary>
    /// <remarks>The conversion rounds the product to four decimal places and preserves absent bounds.</remarks>
    /// <returns>True when every supplied bound could be converted. False indicates a nonfinite conversion.</returns>
    public bool TryConvertInchesToMillimetres(out ThreadSizeLimits millimetres)
    {
        if (TryConvert(Major, out var major) && TryConvert(Pitch, out var pitch) && TryConvert(Minor, out var minor))
        {
            millimetres = new(major, pitch, minor);
            return true;
        }
        millimetres = default;
        return false;
    }

    private static bool HasValidDiameters(ThreadDiameterLimits bounds) => IsFinitePositive(bounds.Minimum) && IsFinitePositive(bounds.Maximum);
    private static bool IsFinitePositive(double? value) => value is not { } number || (double.IsFinite(number) && number > 0);

    private static bool OutOfOrder(ThreadDiameterLimits smaller, ThreadDiameterLimits larger) =>
        smaller.GreatestGiven is { } top && larger.LeastGiven is { } bottom && top >= bottom;

    private static bool TryConvert(ThreadDiameterLimits bounds, out ThreadDiameterLimits millimetres)
    {
        if (TryConvert(bounds.Minimum, out var minimum) && TryConvert(bounds.Maximum, out var maximum))
        {
            millimetres = new(minimum, maximum);
            return true;
        }
        millimetres = default;
        return false;
    }

    private static bool TryConvert(double? bound, out double? millimetres)
    {
        millimetres = null;
        if (bound is not { } value)
            return true;
        if (!ThreadNumberRounding.TryRoundToEven(value * 25.4, 4, out var rounded))
            return false;
        millimetres = rounded;
        return true;
    }
}
