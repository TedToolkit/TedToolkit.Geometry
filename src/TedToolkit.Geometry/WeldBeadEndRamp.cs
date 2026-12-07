// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the FootRamp parameter laws in SolidCore's blend/foot_blend.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>How a span of a weld bead ends.</summary>
public enum WeldBeadEnd
{
    /// <summary>A square cut that retains the entire end section.</summary>
    Square,
    /// <summary>A ramp that shrinks the bead section linearly toward the joint.</summary>
    Taper,
    /// <summary>A quarter-round transition that shrinks the bead section toward the joint.</summary>
    Round,
}

/// <summary>Scales a weld bead's two legs and signed sagitta over one end zone.</summary>
/// <remarks>The tip can be at either end of the parameter interval.</remarks>
public readonly record struct WeldBeadEndRamp
{
    /// <summary>Creates the section law over its leader's end zone.</summary>
    /// <param name="tipParameter">The leader parameter at the point where the bead ends.</param>
    /// <param name="fullSectionParameter">The leader parameter where the section reaches its full size.</param>
    /// <param name="shape">The shape of the end.</param>
    /// <exception cref="ArgumentOutOfRangeException">A parameter or the zone length is nonfinite, or the shape is undefined.</exception>
    public WeldBeadEndRamp(double tipParameter, double fullSectionParameter, WeldBeadEnd shape)
    {
        if (!double.IsFinite(tipParameter))
            throw new ArgumentOutOfRangeException(nameof(tipParameter));
        if (!double.IsFinite(fullSectionParameter - tipParameter))
            throw new ArgumentOutOfRangeException(nameof(fullSectionParameter));
        if (shape is < WeldBeadEnd.Square or > WeldBeadEnd.Round)
            throw new ArgumentOutOfRangeException(nameof(shape));
        TipParameter = tipParameter;
        FullSectionParameter = fullSectionParameter;
        Shape = shape;
    }

    /// <summary>Gets the leader parameter at the bead tip.</summary>
    public double TipParameter { get; }

    /// <summary>Gets the leader parameter at the full section.</summary>
    public double FullSectionParameter { get; }

    /// <summary>Gets the shape of the end.</summary>
    public WeldBeadEnd Shape { get; }

    /// <summary>Gets the common scale factor for the two leg sizes and the signed sagitta.</summary>
    /// <param name="leaderParameter">The parameter along the joint leader.</param>
    /// <returns>The scale clamped to the end zone, or one for a square end or a zone of zero length.</returns>
    public double GetSectionShare(double leaderParameter)
    {
        var length = FullSectionParameter - TipParameter;
        if (Shape == WeldBeadEnd.Square || length == 0)
            return 1;
        var fraction = Math.Clamp((leaderParameter - TipParameter) / length, 0, 1);
        return Shape == WeldBeadEnd.Taper ? fraction : Math.Sqrt(fraction * (2 - fraction));
    }

    /// <summary>Maps a station of the end surface to the parameter along the joint leader.</summary>
    /// <param name="surfaceParameter">The parameter along the end surface, between the tip and full section.</param>
    /// <returns>The supplied parameter for a taper, square end or empty zone. A round end maps uniformly in angle and clamps to its endpoints.</returns>
    public double GetLeaderParameter(double surfaceParameter)
    {
        var length = FullSectionParameter - TipParameter;
        if (Shape != WeldBeadEnd.Round || length == 0)
            return surfaceParameter;
        var fraction = (surfaceParameter - TipParameter) / length;
        if (fraction <= 0)
            return TipParameter;
        if (fraction >= 1)
            return FullSectionParameter;
        return TipParameter + length * (1 - Math.Cos(Math.PI / 2 * fraction));
    }
}
