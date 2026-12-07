// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the standard sketch planes in solidcore-record/src/plane.rs.

namespace TedToolkit.Geometry.Record;

/// <summary>Represents the origin and oriented axes of a planar sketch.</summary>
public readonly record struct SketchPlaneRecord(Coordinate3 Origin, Coordinate3 XAxis, Coordinate3 YAxis)
{
    /// <summary>Gets the top plane with sketch axes +X and +Y and normal +Z.</summary>
    public static SketchPlaneRecord XY { get; } = new(default, new(1, 0, 0), new(0, 1, 0));

    /// <summary>Gets the front plane with sketch axes +X and −Z and normal +Y.</summary>
    public static SketchPlaneRecord XZ { get; } = new(default, new(1, 0, 0), new(0, 0, -1));

    /// <summary>Gets the right plane with sketch axes +Y and +Z and normal +X.</summary>
    public static SketchPlaneRecord YZ { get; } = new(default, new(0, 1, 0), new(0, 0, 1));

    /// <summary>Looks up XY, XZ, YZ, or their aliases Top, Front, and Right, ignoring case.</summary>
    /// <param name="name">The name or alias.</param>
    /// <param name="plane">The oriented sketch plane on success, or the default value.</param>
    /// <returns>Whether the name identifies a standard plane.</returns>
    public static bool TryGetNamed(string? name, out SketchPlaneRecord plane)
    {
        plane = name switch
        {
            _ when EqualsName(name, "XY") || EqualsName(name, "Top") => XY,
            _ when EqualsName(name, "XZ") || EqualsName(name, "Front") => XZ,
            _ when EqualsName(name, "YZ") || EqualsName(name, "Right") => YZ,
            _ => default,
        };
        return plane != default;
    }

    private static bool EqualsName(string? name, string standard) => string.Equals(name, standard, StringComparison.OrdinalIgnoreCase);
}
