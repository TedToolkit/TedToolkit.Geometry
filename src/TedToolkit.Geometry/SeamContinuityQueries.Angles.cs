// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts seam_normal_angle, seam_angle_rounding, and seam_angle_farther in SolidCore's query/continuity.rs.

namespace TedToolkit.Geometry;

public static partial class SeamContinuityQueries
{
    private const double DotProductRoundoff = 8 * 1.1102230246251565e-16;
    private static readonly double MinimumAngleRoundoff = Math.Sqrt(2 * DotProductRoundoff) * (1 + DotProductRoundoff);
    private static readonly (double Start, double End, int Count)[] NormalAngleParts = [(0, 1, 257), (0, 1d / 32, 129), (31d / 32, 1, 129)];
    internal static ReadOnlySpan<(double Start, double End, int Count)> NormalAngleSamplingParts => NormalAngleParts;

    /// <summary>Returns the largest sampled acute angle between two face normals along the interval.</summary>
    /// <param name="curve">The guiding seam curve.</param>
    /// <param name="interval">Its finite modeled interval.</param>
    /// <param name="first">The first face and its normal orientation.</param>
    /// <param name="second">The second face and its normal orientation.</param>
    /// <returns>The maximum angle in radians, or null when fewer than 257 stations can be measured.</returns>
    /// <remarks>Samples 257 stations across the full interval and 129 over each end's first or last 1/32.
    /// Normals are compared up to their sign.</remarks>
    public static double? GetMaximumNormalAngle(ICurve3d curve, ParameterInterval interval, (BrepFace Face, bool IsReversed) first,
        (BrepFace Face, bool IsReversed) second)
    {
        var measured = 0;
        var maximum = 0d;
        foreach (var (start, end, count) in NormalAngleSamplingParts)
        {
            var samples = Sample(curve, interval, first, second, count, start, end);
            foreach (var station in samples)
            {
                var angle = station.Measure.NormalAngleRadians;
                if (!double.IsFinite(angle))
                    return null;
                maximum = Math.Max(maximum, Math.Min(angle, Math.PI - angle));
                measured++;
            }
        }
        return measured >= 257 ? maximum : null;
    }

    /// <summary>Bounds the rounding of a sampled acute normal angle in radians.</summary>
    /// <param name="angleRadians">The measured angle.</param>
    /// <returns>The rounding allowance for the dot product and inverse cosine.</returns>
    public static double GetNormalAngleRoundoff(double angleRadians) =>
        angleRadians >= 2 * MinimumAngleRoundoff ? Math.PI * DotProductRoundoff / angleRadians : MinimumAngleRoundoff;

    /// <summary>Compares two normal angles using the roundoff allowances of both readings.</summary>
    /// <param name="angleRadians">The angle to compare. NaN is treated as farther.</param>
    /// <param name="referenceAngleRadians">The reference reading.</param>
    /// <returns>True when the angle is farther from tangency by more than the combined allowances.</returns>
    public static bool IsNormalAngleFarther(double angleRadians, double referenceAngleRadians) =>
        !(angleRadians <= referenceAngleRadians + GetNormalAngleRoundoff(angleRadians) + GetNormalAngleRoundoff(referenceAngleRadians));
}
