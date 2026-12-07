// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmExtent3d::IntersectsLine3d and SmExtent3d::IntersectLine, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Bounds3d
{
    /// <summary>Whether the infinite line meets the extent within tolerance.</summary>
    /// <remarks>A direction shorter than the native numeric tolerance selects point containment.</remarks>
    public bool IntersectsLine(Point3d origin, Vector3d direction, double tolerance = 0)
    {
        if (direction.LengthSquared < EffectiveZero * EffectiveZero)
            return Contains(origin, tolerance);

        var (min, max) = LineSlab(origin, direction, tolerance, preserveUnbounded: false);
        var midpoint = origin.Along(direction, (min + max) / 2);
        tolerance = Math.Max(tolerance, EffectiveZero * (1 + midpoint.MaximumMagnitude));
        return Contains(midpoint, tolerance) && min < max + EffectiveZero;
    }

    /// <summary>Computes the SMLib crossing count and parameter span of an infinite line.</summary>
    /// <remarks>
    /// The method returns false for a direction shorter than the numeric tolerance or for an
    /// undefined extent. A valid line may have zero crossings, one tangency, or two crossings.
    /// Unbounded faces contribute the native unbounded parameter encodings.
    /// </remarks>
    public bool TryGetLineCrossings(Point3d origin, Vector3d direction, out int count, out ParameterInterval parameters)
    {
        count = 0;
        parameters = ParameterInterval.Empty;
        if (direction.LengthSquared < EffectiveZero * EffectiveZero || !IsDefined)
            return false;

        var (min, max) = LineSlab(origin, direction, 0, preserveUnbounded: true);
        var middleParameter = (min + max) / 2;
        var midpoint = origin.Along(direction, middleParameter);
        var tolerance = EffectiveZero * (1 + midpoint.MaximumMagnitude);
        if (Contains(midpoint, tolerance))
        {
            if (Math.Abs(min - max) < EffectiveZero)
            {
                count = 1;
                parameters = new(middleParameter);
            }
            else if (min < max)
            {
                count = 2;
                parameters = new(min, max);
            }
        }
        else if (Contains(origin.Along(direction, min), tolerance))
        {
            count = 1;
            parameters = new(min);
        }
        else if (Contains(origin.Along(direction, max), tolerance))
        {
            count = 1;
            parameters = new(max);
        }
        return true;
    }

    private (double Min, double Max) LineSlab(Point3d origin, Vector3d direction, double tolerance, bool preserveUnbounded)
    {
        var x = LineAxis(_x, origin.X, direction.X, tolerance, preserveUnbounded);
        var y = LineAxis(_y, origin.Y, direction.Y, tolerance, preserveUnbounded);
        var z = LineAxis(_z, origin.Z, direction.Z, tolerance, preserveUnbounded);
        return (Math.Max(z.Min, Math.Max(x.Min, y.Min)), Math.Min(z.Max, Math.Min(x.Max, y.Max)));
    }

    private static (double Min, double Max) LineAxis(
        ParameterInterval axis, double origin, double direction, double tolerance, bool preserveUnbounded)
    {
        if (!(Math.Abs(direction) > EffectiveZero))
            return (-LargeParameter, LargeParameter);

        var positive = direction > 0;
        var min = positive ? axis.Min : axis.Max;
        var max = positive ? axis.Max : axis.Min;
        var tMin = preserveUnbounded && ParameterInterval.IsUnbounded(min)
            ? ParameterInterval.Unbounded.Min
            : (min + (positive ? -tolerance : tolerance) - origin) / direction;
        var tMax = preserveUnbounded && ParameterInterval.IsUnbounded(max)
            ? ParameterInterval.Unbounded.Max
            : (max + (positive ? tolerance : -tolerance) - origin) / direction;
        return (tMin, tMax);
    }
}
