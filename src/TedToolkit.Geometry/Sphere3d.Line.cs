// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from smgu_LineIntersectSphere in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public readonly partial record struct Sphere3d
{
    /// <summary>Writes the natural line parameters of a tolerance-aware sphere intersection.</summary>
    /// <param name="line">The infinite line to intersect.</param>
    /// <param name="parameters">A destination with room for three parameters in ascending order.</param>
    /// <param name="count">
    /// Zero for a miss, one for touching, and two for crossing. A grazing line inside the
    /// requested tolerance yields three entries, with the closest projection between the two crossings.
    /// </param>
    /// <param name="tolerance">The nonnegative radial tolerance for touching and grazing.</param>
    /// <returns>False when the line or sphere is invalid, or intermediate geometry is unrepresentable.</returns>
    /// <exception cref="ArgumentException">The destination has fewer than three entries.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or non-finite.</exception>
    public bool TryIntersectLine(Line3d line, Span<double> parameters, out int count, double tolerance = 0)
    {
        count = 0;
        if (parameters.Length < 3)
            throw new ArgumentException("The destination must hold three line parameters.", nameof(parameters));
        CircularLineIntersection.ValidateTolerance(tolerance);

        var directionLength = line.Direction.Length;
        if (!double.IsFinite(Radius) || Radius < 0 || !double.IsFinite(directionLength) ||
            directionLength < Line3d.EffectiveZero)
            return false;

        var direction = line.Direction.Divide(directionLength);
        var offset = Center.OffsetFrom(line.Origin);
        var projection = offset.Dot(direction);
        var distance = offset.Cross(direction).Length;
        if (!double.IsFinite(projection) || !double.IsFinite(distance))
            return false;
        if (distance > Radius + tolerance)
            return true;

        if (distance >= Radius || distance > Radius - Line3d.EffectiveZero * (1 + Radius))
        {
            var closest = projection / directionLength;
            if (!double.IsFinite(closest))
                return false;
            parameters[0] = closest;
            count = 1;
            return true;
        }

        var halfChord = CircularLineIntersection.HalfChordLength(Radius, distance);
        var first = CircularLineIntersection.LineParameter(projection, -halfChord, directionLength);
        var last = CircularLineIntersection.LineParameter(projection, halfChord, directionLength);
        if (!double.IsFinite(first) || !double.IsFinite(last))
            return false;

        parameters[0] = first;
        if (distance > Radius - tolerance)
        {
            parameters[1] = projection / directionLength;
            parameters[2] = last;
            count = 3;
        }
        else
        {
            parameters[1] = last;
            count = 2;
        }
        return true;
    }
}
