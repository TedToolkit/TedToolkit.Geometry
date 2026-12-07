// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the target search in SolidCore's solidcore-ops/src/ruled_strip.rs.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Ops;

/// <summary>The result of trying to build and trim a strip with one trial length.</summary>
public abstract record RuledStripAttempt<T, TError>
{
    /// <summary>The trial reaches and is cut by the target.</summary>
    public sealed record Cut(T Value) : RuledStripAttempt<T, TError>;
    /// <summary>The trial is valid and the target misses it.</summary>
    public sealed record Miss : RuledStripAttempt<T, TError>;
    /// <summary>The trial failed to build or cut.</summary>
    public sealed record Failed(TError Error) : RuledStripAttempt<T, TError>;
}

/// <summary>The outcome of searching trial lengths for a strip that reaches its target.</summary>
public abstract record RuledStripTargetResult<T, TError>
{
    /// <summary>A strip reached the target before folding.</summary>
    public sealed record Cut(T Value) : RuledStripTargetResult<T, TError>;
    /// <summary>The target missed the original unfolded strip.</summary>
    public sealed record Missed : RuledStripTargetResult<T, TError>;
    /// <summary>The strip folds before it can reach the target.</summary>
    public sealed record Folded : RuledStripTargetResult<T, TError>;
    /// <summary>A trial failed during halving for a reason other than folding.</summary>
    public sealed record Failed(TError Error) : RuledStripTargetResult<T, TError>;
}

/// <summary>Searches for a ruled surface cut and checks portable strip samples.</summary>
public static class RuledStripOperations
{
    /// <summary>The maximum attempts to find an unfolded length by halving.</summary>
    public const int MaximumHalvingAttempts = 60;

    /// <summary>The maximum attempts between a folded and a valid length.</summary>
    public const int MaximumBisectionAttempts = 24;

    /// <summary>Searches for a strip that reaches a target before folding.</summary>
    /// <param name="reach">The initial length.</param>
    /// <param name="attempt">Builds a trial strip and tests whether the target cuts it.</param>
    /// <param name="isFold">Identifies a fold during the initial halving.</param>
    /// <returns>The cut, a miss, exhausted folding, or the first non-fold failure during halving.</returns>
    /// <remarks>After a fold is bracketed, failed bisection trials form the upper boundary of the search.</remarks>
    public static RuledStripTargetResult<T, TError> FindTarget<T, TError>(double reach,
        Func<double, RuledStripAttempt<T, TError>> attempt, Func<TError, bool> isFold)
    {
        ArgumentNullException.ThrowIfNull(attempt);
        ArgumentNullException.ThrowIfNull(isFold);
        var length = reach;
        double? foldAt = null;
        for (var i = 0; i < MaximumHalvingAttempts; i++)
        {
            switch (attempt(length))
            {
                case RuledStripAttempt<T, TError>.Cut cut:
                    return new RuledStripTargetResult<T, TError>.Cut(cut.Value);
                case RuledStripAttempt<T, TError>.Miss:
                    return foldAt is { } high ? Bisect(length, high, attempt) : new RuledStripTargetResult<T, TError>.Missed();
                case RuledStripAttempt<T, TError>.Failed failed when isFold(failed.Error):
                    foldAt = length;
                    length = RuledStripGeometry.HalveLength(length);
                    break;
                case RuledStripAttempt<T, TError>.Failed failed:
                    return new RuledStripTargetResult<T, TError>.Failed(failed.Error);
                default:
                    throw new ArgumentException("Each trial must report a cut, a miss or a failure.", nameof(attempt));
            }
        }
        return new RuledStripTargetResult<T, TError>.Folded();
    }

    /// <summary>Gets the angle from the normal corresponding to the portable extension angle.</summary>
    public static double? GetRulingAngle(double radians) => RuledStripGeometry.GetRulingAngle(radians);

    /// <summary>Gets the far-edge fitting tolerance for the model and strip sizes.</summary>
    public static double GetFarEdgeTolerance(double size, double length) => RuledStripGeometry.GetFarEdgeTolerance(size, length);

    /// <summary>Tests whether the supplied far edge turns back at a sampled tangent pair.</summary>
    public static bool? HasSampledFold(Func<double, (Coordinate3 Along, Coordinate3 Far)?> tangents)
    {
        ArgumentNullException.ThrowIfNull(tangents);
        return RuledStripGeometry.HasSampledFold(parameter => tangents(parameter) is { } sample
            ? (ReadVector(sample.Along), ReadVector(sample.Far)) : null);
    }

    /// <summary>Tests the distance between portable far-edge and ruling-end positions at the sample points.</summary>
    public static bool? HasSampledDeviation(double tolerance, Func<double, (Coordinate3 Far, Coordinate3 RulingEnd)?> positions)
    {
        ArgumentNullException.ThrowIfNull(positions);
        return RuledStripGeometry.HasSampledDeviation(tolerance, parameter => positions(parameter) is { } sample
            ? (Read(sample.Far), Read(sample.RulingEnd)) : null);
    }

    /// <summary>Tests whether the portable corner separation leaves no usable strip in the supplied direction.</summary>
    public static bool IsCutAway(Coordinate3 step, Coordinate3 direction, double tolerance) =>
        RuledStripGeometry.IsCutAway(ReadVector(step), ReadVector(direction), tolerance);

    private static RuledStripTargetResult<T, TError> Bisect<T, TError>(
        double lower, double upper, Func<double, RuledStripAttempt<T, TError>> attempt)
    {
        for (var i = 0; i < MaximumBisectionAttempts; i++)
        {
            var next = RuledStripGeometry.BisectLength(lower, upper);
            switch (attempt(next))
            {
                case RuledStripAttempt<T, TError>.Cut cut:
                    return new RuledStripTargetResult<T, TError>.Cut(cut.Value);
                case RuledStripAttempt<T, TError>.Miss:
                    lower = next;
                    break;
                case RuledStripAttempt<T, TError>.Failed:
                    upper = next;
                    break;
                default:
                    throw new ArgumentException("Each trial must report a cut, a miss or a failure.", nameof(attempt));
            }
        }
        return new RuledStripTargetResult<T, TError>.Folded();
    }
}
