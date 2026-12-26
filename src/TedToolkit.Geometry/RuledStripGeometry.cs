// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the strip checks in SolidCore's surface/ruled_strip.rs.

namespace TedToolkit.Geometry;

/// <summary>Geometric checks for a ruled surface extending a chain of edges.</summary>
public static class RuledStripGeometry
{
    /// <summary>The largest absolute extension angle in radians.</summary>
    public const double AngleLimit = Math.PI / 2;

    /// <summary>Radian overshoot admitted when a right angle is converted from degrees.</summary>
    public const double AngleRounding = 1e-12;

    /// <summary>The most refinements used when fitting a free far edge.</summary>
    public const int MaximumRefinements = 6;

    /// <summary>The intervals between equally spaced samples, including both endpoints.</summary>
    public const int SampleIntervals = 64;

    /// <summary>Converts a signed angle to the source surface into an angle from its normal.</summary>
    /// <returns>The angle in radians, or null when the input is outside the admitted range.</returns>
    /// <remarks>An overshoot up to <see cref="AngleRounding"/> snaps to the signed right angle.
    /// The result runs from zero along the surface normal to π against it.</remarks>
    public static double? GetRulingAngle(double radians) =>
        double.IsFinite(radians) && Math.Abs(radians) <= AngleLimit + AngleRounding
            ? AngleLimit - Math.Clamp(radians, -AngleLimit, AngleLimit)
            : null;

    /// <summary>Gets the far-edge fitting tolerance from the model size and the strip length.</summary>
    public static double GetFarEdgeTolerance(double size, double length) => 1e-5 * (size + length);

    /// <summary>Tests whether the far edge stops or turns back along the base edge's tangent.</summary>
    public static bool Folds(Vector3d along, Vector3d far) => !(far.Dot(along) > 1e-9 * along.LengthSquared);

    /// <summary>Tests for folding at 65 equally spaced parameters from zero through one.</summary>
    /// <returns>Null if the tangent pair is unavailable at a sample.</returns>
    public static bool? HasSampledFold(Func<double, (Vector3d Along, Vector3d Far)?> tangents)
    {
        ArgumentNullException.ThrowIfNull(tangents);
        for (var i = 0; i <= SampleIntervals; i++)
        {
            if (tangents((double)i / SampleIntervals) is not { } sample)
                return null;
            if (Folds(sample.Along, sample.Far))
                return true;
        }
        return false;
    }

    /// <summary>Tests the distance between the far edge and the ruling ends at the 65 sample parameters.</summary>
    /// <returns>Null if the tolerance is invalid, a sample is unavailable, or its distance is nonfinite.</returns>
    /// <remarks>A false result establishes the tolerance at the samples. Distance between consecutive samples is unmeasured.</remarks>
    public static bool? HasSampledDeviation(double tolerance, Func<double, (Point3d Far, Point3d RulingEnd)?> positions)
    {
        ArgumentNullException.ThrowIfNull(positions);
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            return null;
        for (var i = 0; i <= SampleIntervals; i++)
        {
            if (positions((double)i / SampleIntervals) is not { } sample)
                return null;
            var distance = Math.Sqrt(sample.Far.OffsetFrom(sample.RulingEnd).LengthSquared);
            if (!double.IsFinite(distance))
                return null;
            if (distance > tolerance)
                return true;
        }
        return false;
    }

    /// <summary>Tests whether the trimmed corner separation leaves no usable strip along the edge's direction.</summary>
    public static bool IsCutAway(Vector3d step, Vector3d direction, double tolerance) => step.Dot(direction) <= tolerance;

    /// <summary>Halves a trial length after it folds.</summary>
    public static double HalveLength(double length) => length * .5;

    /// <summary>Returns the midpoint without adding two full-length values.</summary>
    public static double BisectLength(double lower, double upper) => lower * .5 + upper * .5;
}
