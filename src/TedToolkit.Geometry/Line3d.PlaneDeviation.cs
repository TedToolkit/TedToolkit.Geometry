// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SolidCore's geom/axial_section.rs::line_plane_deviation.

namespace TedToolkit.Geometry;

/// <summary>The angular and positional deviation of a line from a plane.</summary>
/// <param name="Tilt">The absolute normal component of the unit line direction, equal to the sine of the angle to the plane.</param>
/// <param name="OriginOffset">The perpendicular distance from the line's origin to the plane in model units.</param>
public readonly record struct LinePlaneDeviation(double Tilt, double OriginOffset);

public readonly partial record struct Line3d
{
    /// <summary>Measures the tilt of this line and its origin's offset from a plane.</summary>
    /// <param name="plane">The plane with a finite origin and a normal at least 1e-12 long.</param>
    /// <param name="deviation">The two nonnegative measurements, or the default value on refusal.</param>
    /// <returns>True when both origins are finite, both directions are usable and the distance is representable.</returns>
    /// <remarks>The line direction must be at least 1e-12 long. Reversing either direction preserves the measurements.</remarks>
    public bool TryGetPlaneDeviation(Plane3d plane, out LinePlaneDeviation deviation)
    {
        deviation = default;
        if (!Origin.IsFinite || !plane.Origin.IsFinite ||
            !Direction.TryGetLengthAndDirection(out var length, out _) || length < EffectiveZero ||
            !plane.Normal.TryGetLengthAndDirection(out var normalLength, out _) || normalLength < EffectiveZero)
            return false;

        var normal = ScaledVector3d.From(plane.Normal);
        var direction = ScaledVector3d.From(Direction);
        var magnitude = normal.Length;
        var offset = ScaledVector3d.From(Origin.OffsetFrom(default)).Subtract(ScaledVector3d.From(plane.Origin.OffsetFrom(default)));
        var distance = Math.Abs(offset.Dot(normal).Divide(magnitude).ToDouble());
        if (!double.IsFinite(distance))
            return false;

        var tilt = Math.Abs(direction.Dot(normal).Divide(direction.Length.Multiply(magnitude)).ToDouble());
        deviation = new(Math.Min(1, tilt), distance);
        return true;
    }
}
