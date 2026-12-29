// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the mesh specification in solidcore-tess/src/spec.rs.

namespace TedToolkit.Geometry.Tess;

/// <summary>Controls the geometric approximation and triangle quality of a B-rep mesh.</summary>
public sealed class BrepMeshSpecification
{
    /// <summary>The default minimum triangle angle sought, 25 degrees in radians.</summary>
    public const double DefaultMinimumAngleRadians = 25 * Math.PI / 180;

    /// <summary>The largest supported minimum angle, 30 degrees in radians.</summary>
    public const double MaximumMinimumAngleRadians = Math.PI / 6;

    /// <summary>Specifies the criteria for the quality mesh path.</summary>
    /// <param name="chordTolerance">The positive finite requested chord error in model units.</param>
    /// <param name="maximumSideLength">The positive finite side length target, or null for one fifth of the body extent.</param>
    /// <param name="minimumAngleRadians">The minimum model-space triangle angle sought, greater than zero and at most π/6.</param>
    /// <exception cref="ArgumentOutOfRangeException">A specified criterion is outside its supported range.</exception>
    public BrepMeshSpecification(double chordTolerance, double? maximumSideLength = null,
        double minimumAngleRadians = DefaultMinimumAngleRadians)
    {
        if (!(chordTolerance > 0 && double.IsFinite(chordTolerance)))
            throw new ArgumentOutOfRangeException(nameof(chordTolerance));
        if (maximumSideLength is double side && !(side > 0 && double.IsFinite(side)))
            throw new ArgumentOutOfRangeException(nameof(maximumSideLength));
        if (!(minimumAngleRadians > 0 && minimumAngleRadians <= MaximumMinimumAngleRadians))
            throw new ArgumentOutOfRangeException(nameof(minimumAngleRadians));
        ChordTolerance = chordTolerance;
        MaximumSideLength = maximumSideLength;
        MinimumAngleRadians = minimumAngleRadians;
    }

    /// <summary>Gets the requested chord error before the model size floor is applied.</summary>
    public double ChordTolerance { get; }

    /// <summary>Gets the optional baseline triangle side length target in model units.</summary>
    public double? MaximumSideLength { get; }

    /// <summary>Gets whether to triangulate authored planar faces using shared boundary samples alone.</summary>
    /// <remarks>An authored spline follows the shaped mesh path even when its support is geometrically planar.
    /// The side length target and minimum angle still apply to noncompact faces.</remarks>
    public bool CompactPlanarFaces { get; init; }

    /// <summary>Gets the minimum model-space angle sought by triangle shaping.</summary>
    public double MinimumAngleRadians { get; }
}
