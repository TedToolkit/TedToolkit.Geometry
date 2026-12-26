// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/frame.rs::z_frame.

namespace TedToolkit.Geometry;

/// <summary>Why a placement direction cannot define a proper frame.</summary>
public enum ZFrameRefusal
{
    /// <summary>The requested placement frame was constructed.</summary>
    None,
    /// <summary>The Z direction is zero or nonfinite.</summary>
    NoZ,
    /// <summary>A supplied X direction is zero or nonfinite.</summary>
    NoX,
    /// <summary>The supplied X direction is parallel to Z within the direction threshold.</summary>
    XAlongZ,
}

public readonly partial record struct Transform3d
{
    /// <summary>Creates a proper placement frame with its Z axis along the requested direction.</summary>
    /// <param name="zDirection">Any finite nonzero direction for Z.</param>
    /// <param name="xDirection">An optional finite nonzero direction whose perpendicular part determines X.</param>
    /// <param name="frame">The rotation at the world origin on success.</param>
    /// <param name="refusal">The invalid direction when construction fails.</param>
    /// <returns>True when the directions define a placement.</returns>
    /// <remarks>Without a supplied X direction, the rotation is the shortest turn from world Z to the requested Z.
    /// Within the native antipodal threshold it takes a half turn about world X. A supplied X must have a
    /// perpendicular part greater than 10⁻⁹ of its length.</remarks>
    public static bool TryCreateZFrame(Vector3d zDirection, Vector3d? xDirection, out Transform3d frame,
        out ZFrameRefusal refusal)
    {
        frame = default;
        refusal = ZFrameRefusal.NoZ;
        if (!TryReadAnyUnit(zDirection, out var z))
            return false;

        if (xDirection is { } requested)
        {
            refusal = ZFrameRefusal.NoX;
            if (!TryReadAnyUnit(requested, out var x))
                return false;
            x = x.Subtract(z.Scale(x.Dot(z)));
            var length = Math.Sqrt(x.LengthSquared);
            refusal = ZFrameRefusal.XAlongZ;
            if (!(length > 1e-9 && double.IsFinite(length)))
                return false;
            x = x.Divide(length);
            frame = new(default(Point3d), x, z.Cross(x), z);
        }
        else
        {
            var (a, b, c) = (z.X, z.Y, z.Z);
            // The equivalent stable denominator avoids losing precision near the negative Z axis.
            var k = c < 0 ? (a * a + b * b) / (1 - c) : 1 + c;
            frame = k <= 1e-12
                ? new(default(Point3d), new(1, 0, 0), new(0, -1, 0), new(0, 0, -1))
                : new(default(Point3d), new(1 - a * a / k, -a * b / k, -a),
                    new(-a * b / k, 1 - b * b / k, -b), z);
        }
        refusal = ZFrameRefusal.None;
        return true;

        static bool TryReadAnyUnit(Vector3d direction, out Vector3d unit)
        {
            unit = default;
            var scale = direction.MaximumMagnitude;
            if (!direction.IsFinite || !(scale > 0))
                return false;
            unit = direction.Divide(scale);
            var squared = unit.LengthSquared;
            if (Math.Abs(squared - 1) > 1e-24)
                unit = unit.Divide(Math.Sqrt(squared));
            return true;
        }
    }
}
