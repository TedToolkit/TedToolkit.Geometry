// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports cad-geom/src/chord_step.rs::next_station and chord_copies at SolidCore 0c742e1d.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>Describes why a straight-line pitch could not be followed along a path.</summary>
public enum ChordStepError
{
    /// <summary>The requested station or placements are available.</summary>
    None,
    /// <summary>No chord of the requested length was found within the search budget.</summary>
    TooTight,
    /// <summary>The requested spacing would take a copy beyond the open path.</summary>
    PastEnd,
    /// <summary>The pitch, initial station, point or required tangent is invalid.</summary>
    Invalid,
}

/// <summary>Places a path copy relative to the original occurrence.</summary>
/// <param name="Station">Arc distance from the path origin in model units.</param>
/// <param name="Offset">Translation from the original start to the copy's start.</param>
/// <param name="Turn">Right-handed angle in radians about the supplied normal, measured from the original chord.</param>
public readonly record struct ChordCopy(double Station, Vector3d Offset, double Turn)
{
    /// <summary>Rotates about the original start and then translates to the copy's station.</summary>
    /// <param name="start">The model point at the original station.</param>
    /// <param name="normal">The path normal used to measure the turn.</param>
    /// <returns>The rigid placement from the original occurrence to this copy.</returns>
    /// <exception cref="ArgumentException">The placement involves nonfinite inputs or a nonzero turn without a usable axis.</exception>
    public Transform3d GetPlacement(Point3d start, Vector3d normal)
    {
        // SolidCraft crates/doc/src/eval.rs::straight_spaced_copies adds the world
        // offset to the rotation's translation column after rotating about the pin.
        if (!start.IsFinite || !Offset.IsFinite)
            throw new ArgumentException("The pattern start and offset must be finite.");
        return Turn == 0
            ? Transform3d.CreateTranslation(Offset)
            : Transform3d.CreateAxisRotation(start, normal, Turn).Translate(Offset);
    }
}

/// <summary>Spaces copies by the straight distance between consecutive starts on a path.</summary>
/// <remarks>The caller supplies an arc-distance evaluator. On an open path the evaluator must
/// return the endpoint for stations beyond the end. A closed path can wrap the supplied station.</remarks>
public static class ChordSpacing
{
    private const int ReachSteps = 64;
    private const int ProbesPerStep = 8;
    private const int Bisections = 64;
    private const int ReservationLimit = 4096;

    /// <summary>Finds the first forward bracket reaching a chord of the specified length and bisects it.</summary>
    /// <param name="pointAt">Reads a point by arc distance, returning null when evaluation fails.</param>
    /// <param name="from">The current station in model units.</param>
    /// <param name="step">A finite positive chord length.</param>
    /// <param name="station">The upper station of the final bracket on success.</param>
    /// <param name="error">The source refusal category on failure.</param>
    /// <param name="end">The end of an open path, or null when the path can continue.</param>
    /// <returns>True when a forward chord is found in the bounded search.</returns>
    public static bool TryGetNextStation(Func<double, Point3d?> pointAt, double from, double step,
        out double station, out ChordStepError error, double? end = null)
    {
        ArgumentNullException.ThrowIfNull(pointAt);
        station = default;
        error = ChordStepError.Invalid;
        if (!(double.IsFinite(step) && step > 0 && double.IsFinite(from)) || pointAt(from) is not { IsFinite: true } origin)
            return false;

        var probe = step / ProbesPerStep;
        var lower = from;
        var upper = from + step;
        var attempts = 0;
        while (true)
        {
            if (pointAt(upper) is not { IsFinite: true } point)
                return false;
            if (!(Math.Sqrt(point.OffsetFrom(origin).LengthSquared) - step < 0))
                break;
            if (end.HasValue && upper >= end.Value)
            {
                error = ChordStepError.PastEnd;
                return false;
            }
            lower = upper;
            upper = end.HasValue ? double.MinNumber(upper + probe, end.Value) : upper + probe;
            if (++attempts > ReachSteps * ProbesPerStep)
            {
                error = ChordStepError.TooTight;
                return false;
            }
        }
        for (var i = 0; i < Bisections; i++)
        {
            var midpoint = .5 * (lower + upper);
            if (pointAt(midpoint) is not { IsFinite: true } candidate)
                return false;
            if (Math.Sqrt(candidate.OffsetFrom(origin).LengthSquared) - step < 0)
                lower = midpoint;
            else
                upper = midpoint;
        }
        station = upper;
        error = ChordStepError.None;
        return true;
    }

    /// <summary>Computes the translated and optionally rotated copies after the original placement.</summary>
    /// <param name="pointAt">The finite position at a path station or null when unavailable.</param>
    /// <param name="tangentAt">The direction for an oriented copy with no following chord.</param>
    /// <param name="normal">The unit axis of positive turns.</param>
    /// <param name="orient">Whether each placement turns with its outgoing chord.</param>
    /// <param name="from">The original station on the path.</param>
    /// <param name="step">Straight distance between consecutive starts.</param>
    /// <param name="count">Number of occurrences including the original.</param>
    /// <param name="copies">The placements after the original, or an empty array on refusal.</param>
    /// <param name="error">The reason for refusal, or <see cref="ChordStepError.None"/>.</param>
    /// <param name="end">The end of an open path, or null for an unbounded or wrapping station clock.</param>
    /// <returns>True if the entire pattern fits and every required evaluation succeeds.</returns>
    public static bool TryCreateCopies(Func<double, Point3d?> pointAt, Func<double, Vector3d?> tangentAt,
        Vector3d normal, bool orient, double from, double step, int count, out ImmutableArray<ChordCopy> copies,
        out ChordStepError error, double? end = null)
    {
        ArgumentNullException.ThrowIfNull(pointAt);
        ArgumentNullException.ThrowIfNull(tangentAt);
        copies = [];
        error = ChordStepError.Invalid;
        if (count < 0)
            return false;

        var starts = new List<double>(Math.Min(count, ReservationLimit - 1) + 1) { from };
        var station = from;
        for (var i = 1; i < count; i++)
        {
            if (!TryGetNextStation(pointAt, station, step, out station, out error, end))
                return false;
            starts.Add(station);
        }
        if (PastEnd(station, end))
        {
            error = ChordStepError.PastEnd;
            return false;
        }
        // The look-ahead controls the last turn. A refused look-ahead still permits its local tangent.
        if (orient && TryGetNextStation(pointAt, station, step, out var after, out _, end) && !PastEnd(after, end))
            starts.Add(after);

        error = ChordStepError.Invalid;
        if (pointAt(from) is not { IsFinite: true } origin)
            return false;
        var initial = default(Vector3d);
        if (orient && !TryReadDirection(0, out initial))
            return false;
        var result = ImmutableArray.CreateBuilder<ChordCopy>(Math.Min(Math.Max(0, count - 1), ReservationLimit));
        for (var i = 1; i < count; i++)
        {
            var turn = 0d;
            if (orient)
            {
                if (!TryReadDirection(i, out var direction))
                    return false;
                turn = DeterministicAtan2.Evaluate(initial.Cross(direction).Dot(normal), initial.Dot(direction));
            }
            if (pointAt(starts[i]) is not { IsFinite: true } point)
                return false;
            result.Add(new(starts[i], point.OffsetFrom(origin), turn));
        }
        copies = result.DrainToImmutable();
        error = ChordStepError.None;
        return true;

        bool TryReadDirection(int index, out Vector3d direction)
        {
            direction = default;
            if (index + 1 < starts.Count)
            {
                if (pointAt(starts[index + 1]) is not { IsFinite: true } next ||
                    pointAt(starts[index]) is not { IsFinite: true } current)
                    return false;
                direction = next.OffsetFrom(current);
                if (Math.Sqrt(direction.LengthSquared) > 1e-12)
                    return true;
            }
            if (tangentAt(starts[index]) is not { IsFinite: true } tangent)
                return false;
            direction = tangent;
            return true;
        }
    }

    private static bool PastEnd(double station, double? end) =>
        end.HasValue && station > end.Value * (1 + 1e-5) + 1e-6;
}
