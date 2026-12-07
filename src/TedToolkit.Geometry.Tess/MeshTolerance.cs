// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-tess/src/tolerance.rs.

namespace TedToolkit.Geometry.Tess;

/// <summary>A requested chord error and optional facet-turn limit for mesh generation.</summary>
/// <param name="Chord">The requested chord error in model units.</param>
/// <param name="FacetAngleRadians">The requested facet turn in radians, or null for chord error alone.</param>
public readonly record struct MeshTolerance(double Chord, double? FacetAngleRadians = null)
{
    /// <summary>The 20-degree angle used by the display tolerance preset.</summary>
    public const double DisplayAngleRadians = Math.PI / 9;

    /// <summary>Combines a chord error with the display facet angle.</summary>
    public static MeshTolerance ForDisplay(double chord) => new(chord, DisplayAngleRadians);

    /// <summary>Uses one thousandth of the model's bounding-box diagonal, with a minimum of 0.001 model units.</summary>
    /// <param name="modelSize">The bounding-box diagonal length. A negative or NaN value uses the minimum.</param>
    public static MeshTolerance ForDisplaySize(double modelSize) => ForDisplay(double.MaxNumber(modelSize * .001, .001));

    /// <summary>Uses one hundredth of the model size divided by the detail level, with a minimum of 0.001 model units.</summary>
    /// <param name="modelSize">The bounding-box diagonal. A negative or NaN value uses the minimum.</param>
    /// <param name="detail">The requested detail level, clamped to the range from one to eight.</param>
    /// <returns>A chord error and 20-degree facet limit for a coarse mesh.</returns>
    public static MeshTolerance ForCoarseSize(double modelSize, int detail = 1) =>
        ForDisplay(double.MaxNumber(modelSize * .01 / Math.Clamp(detail, 1, 8), .001));

    /// <summary>Uses one five-thousandth of the model's bounding-box diagonal, with a minimum of 0.001 model units.</summary>
    /// <param name="modelSize">The bounding-box diagonal length. A negative or NaN value uses the minimum.</param>
    public static MeshTolerance ForExportSize(double modelSize) => new(double.MaxNumber(modelSize * .0002, .001));

    /// <summary>Resolves the requested tolerance to the adaptive sampling criteria used for a model of the given size.</summary>
    /// <param name="modelSize">The bounding-box diagonal, or zero for an independent curve. A negative or NaN value adds no size floor.</param>
    /// <returns>Options with a chord error of at least one millionth of the size.</returns>
    /// <remarks>A nonpositive or nonfinite chord uses 0.05 model units before the size floor applies.
    /// A positive finite angle is limited to between one degree and π. Other angles disable the facet criterion.
    /// The facet criterion applies above one thousandth of the effective chord error.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The size is positive infinity and cannot produce a finite chord criterion.</exception>
    public BrepTessellationOptions ToOptions(double modelSize = 0)
    {
        if (double.IsPositiveInfinity(modelSize))
            throw new ArgumentOutOfRangeException(nameof(modelSize));
        var chord = double.IsFinite(Chord) && Chord > 0 ? Chord : .05;
        double? angle = FacetAngleRadians is double value && double.IsFinite(value) && value > 0
            ? Math.Clamp(value, Math.PI / 180, Math.PI) : null;
        return new(double.MaxNumber(chord, modelSize * .000001), angle);
    }

    /// <summary>Gets the original coefficient bits for indexing results by their requested tolerances.</summary>
    /// <returns>The exact bits of the chord error and of the facet angle when present.</returns>
    public (ulong ChordBits, ulong? FacetAngleBits) GetBitwiseKey() =>
        (BitConverter.DoubleToUInt64Bits(Chord), FacetAngleRadians is double angle ? BitConverter.DoubleToUInt64Bits(angle) : null);
}
