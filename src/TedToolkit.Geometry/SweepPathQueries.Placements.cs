// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts carry, line_placements, turn_placements, and the station walk in sweep/segments.rs.

namespace TedToolkit.Geometry;

/// <summary>The rigid motions that carry a sweep profile from its initial position to three path stations.</summary>
/// <param name="Start">The identity motion.</param>
/// <param name="Middle">The motion at the middle station chosen by the sweep.</param>
/// <param name="End">The motion at the end of the path.</param>
public readonly record struct SweepPathPlacements(Transform3d Start, Transform3d Middle, Transform3d End);

public static partial class SweepPathQueries
{
    /// <summary>Computes rigid placements along a certified chain of line and rotation segments.</summary>
    /// <param name="segments">The directed segments in path order.</param>
    /// <param name="gapTolerance">The finite nonnegative tolerance between adjacent endpoints.</param>
    /// <param name="turnTolerance">The finite nonnegative tolerance on one minus the tangent cosine.</param>
    /// <param name="minimumLength">The finite nonnegative lower limit for each line length or rotation radius.</param>
    /// <returns>The motions at the start, at half the total arc length, and at the end.</returns>
    /// <exception cref="ArgumentException">The segments cannot be proved to form a joined tangent path.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">The path length or a rigid motion exceeds the finite range.</exception>
    /// <remarks>Start is the identity so the caller's profile starts in its authored position. A rotation acts about its world axis.</remarks>
    public static SweepPathPlacements CreatePlacements(ReadOnlySpan<SweepPathSegment> segments, double gapTolerance = 1e-9,
        double turnTolerance = 1e-12, double minimumLength = 1e-12)
    {
        if (CheckSegmentJoins(segments, gapTolerance, turnTolerance, minimumLength).Verdict != ToleranceVerdict.Yes)
            throw new ArgumentException("The segments must form a certified tangent sweep path.", nameof(segments));

        var lengths = new double[segments.Length];
        var total = 0d;
        for (var i = 0; i < segments.Length; i++)
        {
            if (!segments[i].TryGetLength(out var length) || !(length > 0))
                throw new ArithmeticException("A sweep segment's length cannot be represented.");
            lengths[i] = length;
            total += length;
        }
        if (!double.IsFinite(total))
            throw new ArithmeticException("The sweep path length exceeds the finite range.");

        var remaining = .5 * total;
        Transform3d? middle = null;
        var current = Transform3d.Identity;
        for (var i = 0; i < segments.Length; i++)
        {
            var length = lengths[i];
            if (middle is null && (remaining <= length || i == segments.Length - 1))
                middle = Carry(segments[i], current, Math.Min(remaining, length) / length);
            current = Carry(segments[i], current, 1);
            remaining -= length;
        }
        return new(Transform3d.Identity, middle.GetValueOrDefault(), current);
    }

    internal static Transform3d Carry(SweepPathSegment segment, Transform3d current, double fraction)
    {
        var result = segment.Line is { } line
            ? current.Translate(line.End.OffsetFrom(line.Start).Scale(fraction))
            : segment.Rotation is { } arc ? current.Rotate(arc.Center, arc.Axis, fraction * arc.AngleRadians)
            : throw new ArgumentException("A sweep segment needs a line or a rotation.", nameof(segment));
        if (!(result.Origin.IsFinite && result.XAxis.IsFinite && result.YAxis.IsFinite && result.ZAxis.IsFinite))
            throw new ArithmeticException("A sweep placement exceeds the finite range.");
        return result;
    }
}
