// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/axial_section.rs::screw_speed_range.

namespace TedToolkit.Geometry;

/// <summary>Measures spatial quantities under screw motion.</summary>
public static class ScrewMotionQueries
{
    /// <summary>Finds the minimum and maximum signed normal speed of points under screw motion.</summary>
    /// <param name="axis">The screw axis with a finite origin and a direction at least 1e-12 long.</param>
    /// <param name="sectionNormal">The section's oriented normal, at least 1e-12 long.</param>
    /// <param name="pitch">The finite signed travel along the directed axis per positive full turn, in model units.</param>
    /// <param name="points">A nonempty set of finite points.</param>
    /// <param name="range">The ordered extrema in model units per radian, or the default value on refusal.</param>
    /// <returns>True when the inputs and resulting speeds are finite and the directions are usable.</returns>
    /// <remarks>The speed is affine in position, so the extrema also apply to the convex hull of the points.</remarks>
    public static bool TryGetNormalSpeedRange(Line3d axis, Vector3d sectionNormal, double pitch,
        ReadOnlySpan<Point3d> points, out (double Minimum, double Maximum) range)
    {
        range = default;
        if (points.IsEmpty || !axis.Origin.IsFinite || !double.IsFinite(pitch) ||
            !axis.Direction.TryGetLengthAndDirection(out var axisLength, out _) || axisLength < Line3d.EffectiveZero ||
            !sectionNormal.TryGetLengthAndDirection(out var normalLength, out _) || normalLength < Line3d.EffectiveZero)
            return false;

        var direction = ScaledVector3d.From(axis.Direction);
        var normal = ScaledVector3d.From(sectionNormal);
        var origin = ScaledVector3d.From(axis.Origin.OffsetFrom(default));
        // Keep the raw axis ratios through the cross product so that an exactly axial
        // displacement still has zero rotation speed after normalization.
        var normalization = direction.Length.Multiply(normal.Length);
        var rise = ScaledNumber.From(pitch).Divide(ScaledNumber.From(Math.Tau)).Multiply(normal.Dot(direction));
        var minimum = double.PositiveInfinity;
        var maximum = double.NegativeInfinity;
        foreach (var point in points)
        {
            if (!point.IsFinite)
                return false;
            var offset = ScaledVector3d.From(point.OffsetFrom(default)).Subtract(origin);
            var speed = direction.Cross(offset).Dot(normal).Add(rise).Divide(normalization).ToDouble();
            if (!double.IsFinite(speed))
                return false;
            minimum = Math.Min(minimum, speed);
            maximum = Math.Max(maximum, speed);
        }

        range = (minimum, maximum);
        return true;
    }
}
