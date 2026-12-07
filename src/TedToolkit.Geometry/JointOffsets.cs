// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts query/joint_offset.rs in SolidCore.

namespace TedToolkit.Geometry;

/// <summary>A linear map from lateral offsets along projected world axes to offsets in an attachment frame.</summary>
/// <param name="FrameX">The row mapping a pair of offsets to the frame X component.</param>
/// <param name="FrameY">The row mapping a pair of offsets to the frame Y component.</param>
public readonly record struct JointOffsetMap(Vector2d FrameX, Vector2d FrameY)
{
    /// <summary>Converts an offset pair to the attachment frame coordinates.</summary>
    /// <param name="offset">The offset pair in the projected world directions.</param>
    /// <returns>The two attachment-frame offsets.</returns>
    public Vector2d Transform(Vector2d offset) => new(FrameX.Dot(offset), FrameY.Dot(offset));
}

/// <summary>Converts lateral offsets measured along world directions projected onto a joint plane.</summary>
public static class JointOffsets
{
    /// <summary>Gets the two lateral offset directions in the plane perpendicular to a normal.</summary>
    /// <param name="normal">A finite vector normal to the joint plane, at least 1e-12 long.</param>
    /// <returns>Unit world X and Y axes projected into the plane, replacing the more nearly normal one with world Z when needed.</returns>
    /// <remarks>The dominant normal component is resolved in Z, X, Y order for ties. The projected axes can be skew.
    /// World X and Y are returned when the normal's squared length overflows.</remarks>
    /// <exception cref="ArgumentException">The normal is nonfinite or too short.</exception>
    public static (Vector3d X, Vector3d Y) GetAxes(Vector3d normal)
    {
        var square = normal.LengthSquared;
        if (!normal.IsFinite || square < Line3d.EffectiveZero * Line3d.EffectiveZero)
            throw new ArgumentException("A finite normal at least 1e-12 long is required.", nameof(normal));
        // This query uses the kernel's direct unitization, including its world-axis fallback when the squared length overflows.
        var n = Math.Abs(square - 1) > 1e-24 ? normal.Divide(Math.Sqrt(square)) : normal;
        var x = new Vector3d(1, 0, 0);
        var y = new Vector3d(0, 1, 0);
        var z = new Vector3d(0, 0, 1);
        var ax = Math.Abs(n.X);
        var ay = Math.Abs(n.Y);
        var az = Math.Abs(n.Z);
        if (az < Math.Max(ax, ay))
        {
            if (ax >= ay)
                x = z;
            else
                y = z;
        }
        return (Project(x), Project(y));

        Vector3d Project(Vector3d axis)
        {
            var planar = axis.Subtract(n.Scale(axis.Dot(n)));
            return planar.Divide(planar.Length);
        }
    }

    /// <summary>Builds the linear map from projected world offsets to the joint's attachment-frame offsets.</summary>
    /// <param name="attachment">The attachment transform. The map uses its world-space basis vectors.</param>
    /// <param name="sign">A finite sense multiplier. Use −1 for the second attachment and +1 for the first.</param>
    /// <returns>The map to offsets along the attachment's X and Y axes.</returns>
    /// <exception cref="ArgumentException">An axis or sign is invalid, or the Z axis is too short.</exception>
    public static JointOffsetMap GetMap(Transform3d attachment, double sign = 1)
    {
        var x = attachment.XAxis;
        var y = attachment.YAxis;
        if (!x.IsFinite || !y.IsFinite)
            throw new ArgumentException("The attachment's axes must be finite.", nameof(attachment));
        if (!double.IsFinite(sign))
            throw new ArgumentException("The sense multiplier must be finite.", nameof(sign));
        var (u, v) = GetAxes(attachment.ZAxis);
        return new(new(-sign * u.Dot(x), -sign * v.Dot(x)), new(-sign * u.Dot(y), -sign * v.Dot(y)));
    }
}
