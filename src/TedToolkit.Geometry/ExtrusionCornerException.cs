// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the refusal data in solidcore/src/primitive/primitive_creation/p2/taper_walls.rs.

namespace TedToolkit.Geometry;

/// <summary>Identifies a geometry check that prevents a draft corner from closing.</summary>
public enum ExtrusionCornerRefusal
{
    /// <summary>The two wall sections remain apart.</summary>
    Apart,
    /// <summary>The profile support or its seam cannot be continued exactly.</summary>
    NotExact,
    /// <summary>A wall closes and leaves an unresolved ridge or end section.</summary>
    WallCloses,
}

/// <summary>Reports a refused draft corner and its location on the original profile.</summary>
public sealed class ExtrusionCornerException : ArithmeticException
{
    internal ExtrusionCornerException(ExtrusionCornerRefusal reason, Point3d corner)
        : base(reason switch
        {
            ExtrusionCornerRefusal.Apart => "The continued draft walls do not meet.",
            ExtrusionCornerRefusal.NotExact => "The draft wall cannot be continued exactly.",
            ExtrusionCornerRefusal.WallCloses => "A draft wall closes at an unresolved ridge or end section.",
            _ => "The draft corner cannot be closed.",
        })
    {
        Reason = reason;
        Corner = corner;
    }

    /// <summary>Gets the geometry check that prevented construction.</summary>
    public ExtrusionCornerRefusal Reason { get; }

    /// <summary>Gets the location on the source profile associated with the refusal.</summary>
    public Point3d Corner { get; }
}
