// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the flat and circular contours in prism/fill.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents the shape of a planar closure between two wall endpoints.</summary>
public readonly record struct PlanarChannelClosure
{
    private PlanarChannelClosure(double sagitta, double toeOverlap = 0) => (Sagitta, ToeOverlap) = (sagitta, toeOverlap);

    /// <summary>Gets the signed height from the chord, positive toward the outside of the channel.</summary>
    public double Sagitta { get; }

    /// <summary>Gets the distance that each transition extends beyond its toe along the adjacent side.</summary>
    public double ToeOverlap { get; }

    /// <summary>Gets a straight closure along the chord.</summary>
    public static PlanarChannelClosure Flat => default;

    /// <summary>Creates an outward circular closure with a sharp toe at each end.</summary>
    /// <param name="height">The positive finite height above the chord.</param>
    /// <returns>The requested convex closure.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The height is invalid.</exception>
    public static PlanarChannelClosure Convex(double height)
    {
        if (!(height > 0 && double.IsFinite(height)))
            throw new ArgumentOutOfRangeException(nameof(height));
        return new(height);
    }

    /// <summary>Creates an inward circular closure with a sharp toe at each end.</summary>
    /// <param name="depth">The positive finite depth below the chord.</param>
    /// <returns>The requested concave closure.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The depth is invalid.</exception>
    public static PlanarChannelClosure Concave(double depth)
    {
        if (!(depth > 0 && double.IsFinite(depth)))
            throw new ArgumentOutOfRangeException(nameof(depth));
        return new(-depth);
    }

    /// <summary>Creates a convex crest with circular transitions tangent to the adjacent sides.</summary>
    /// <param name="height">The positive finite crest height above the chord.</param>
    /// <param name="overlap">The finite nonnegative distance the transitions extend past the toes.</param>
    /// <returns>The requested closure. A zero overlap gives a sharp-toed convex arc.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The height or overlap is invalid.</exception>
    public static PlanarChannelClosure ConvexBlended(double height, double overlap)
    {
        if (!(height > 0 && double.IsFinite(height)))
            throw new ArgumentOutOfRangeException(nameof(height));
        if (!(overlap >= 0 && double.IsFinite(overlap)))
            throw new ArgumentOutOfRangeException(nameof(overlap));
        return new(height, overlap);
    }
}

/// <summary>Represents the end closures and depth for a planar channel fill.</summary>
/// <param name="Near">The closure at the near toes.</param>
/// <param name="Far">The closure at the far wall ends when a through channel is filled whole.</param>
/// <param name="Depth">The positive finite requested depth, or null for the full channel.</param>
public readonly record struct PlanarChannelFillOptions(PlanarChannelClosure Near = default,
    PlanarChannelClosure Far = default, double? Depth = null);

/// <summary>Identifies a channel closure by its position along the walls.</summary>
public enum PlanarChannelFillSide
{
    /// <summary>The closure at the near toes.</summary>
    Near,
    /// <summary>The closure at the far wall ends.</summary>
    Far,
}

/// <summary>Describes why a planar channel section could not be built.</summary>
public enum PlanarChannelFillFailure
{
    /// <summary>The filled section was built.</summary>
    None,
    /// <summary>The walls and closures fail to enclose one admitted region.</summary>
    InvalidSection,
    /// <summary>The height or depth is below the smallest admitted circular arc and above the flat tolerance.</summary>
    FaceTooShallow,
    /// <summary>The convex closure would turn by more than half a circle.</summary>
    ConvexFaceTooHigh,
    /// <summary>The concave closure would touch or cross a retained boundary.</summary>
    ConcaveFaceCrossesBoundary,
    /// <summary>The concave closure would turn by more than half a circle.</summary>
    ConcaveFaceTooDeep,
    /// <summary>The sides lack a depth normal or an admissible tangent circle at the requested blend.</summary>
    BlendedToesOffChord,
}

/// <summary>Represents a refusal and the available size correction.</summary>
/// <param name="Failure">The reason the operation failed.</param>
/// <param name="Side">The affected closure, when the failure applies to a closure.</param>
/// <param name="SuggestedSize">The positive height or depth to retry for a size refusal, when one is available.</param>
public readonly record struct PlanarChannelFillRefusal(PlanarChannelFillFailure Failure,
    PlanarChannelFillSide? Side = null, double? SuggestedSize = null);

/// <summary>Represents the dip of a concave closure relative to its chord and toes.</summary>
/// <param name="ChordDepth">The depth perpendicular to the closure chord.</param>
/// <param name="BelowLeftToe">The maximum depth from the left wall endpoint along the inward depth direction.</param>
/// <param name="BelowRightToe">The maximum depth from the right wall endpoint along the inward depth direction.</param>
/// <param name="ChannelDepthRatio">The chord depth divided by the full channel depth.</param>
public readonly record struct PlanarChannelDip(double ChordDepth, double BelowLeftToe, double BelowRightToe,
    double ChannelDepthRatio);

/// <summary>Represents a convex closure whose toe overlaps were within the construction tolerance.</summary>
/// <param name="RequestedOverlap">The requested distance beyond each toe.</param>
/// <param name="RequestedHeight">The requested height above the chord.</param>
/// <param name="EffectiveHeight">The height selected for the sharp-toe closure before the flat fallback is applied.</param>
public readonly record struct PlanarChannelSharpToes(double RequestedOverlap, double RequestedHeight, double EffectiveHeight);
