// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts smgu_ConesAreDisjointPerpen in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Predicates on cones of spatial directions.</summary>
public static class DirectionalConeGeometry
{
    /// <summary>Determines whether two direction cones contain no pair of perpendicular directions.</summary>
    /// <param name="firstAxis">The nonzero first cone axis.</param>
    /// <param name="firstHalfAngleRadians">The nonnegative half-angle of the first cone.</param>
    /// <param name="secondAxis">The nonzero second cone axis.</param>
    /// <param name="secondHalfAngleRadians">The nonnegative half-angle of the second cone.</param>
    /// <returns>True for certified perpendicular separation. Invalid axes or half-angles yield false.</returns>
    public static bool ArePerpendicularlyDisjoint(Vector3d firstAxis, double firstHalfAngleRadians,
        Vector3d secondAxis, double secondHalfAngleRadians)
    {
        if (!double.IsFinite(firstHalfAngleRadians) || !double.IsFinite(secondHalfAngleRadians) ||
            firstHalfAngleRadians < 0 || secondHalfAngleRadians < 0 ||
            !firstAxis.TryNormalizeDirection(out var first) || !secondAxis.TryNormalizeDirection(out var second))
            return false;

        var deviation = Math.Atan2(Math.Abs(first.Dot(second)), first.Cross(second).Length);
        return deviation > firstHalfAngleRadians + secondHalfAngleRadians + 1e-6;
    }
}
