// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts blend/fillet_section/smooth_interior.rs from pinned SolidCore.

namespace TedToolkit.Geometry;

/// <summary>Gets the value and first two displacement derivatives of a compact correction kernel.</summary>
/// <param name="Value">The kernel value.</param>
/// <param name="FirstDerivative">The first derivative with respect to station displacement.</param>
/// <param name="SecondDerivative">The second derivative with respect to station displacement.</param>
public readonly record struct SmoothInteriorCorrectionJet(double Value, double FirstDerivative, double SecondDerivative);

/// <summary>Evaluates the compact correction kernels for a G² section station.</summary>
public static class SmoothInteriorCorrection
{
    /// <summary>Evaluates the two compact correction kernels and their sided displacement derivatives.</summary>
    /// <param name="displacement">The finite signed distance in station parameters from the crossing.</param>
    /// <param name="width">The positive finite half-width of the correction window.</param>
    /// <param name="side">The limit to use at zero displacement.</param>
    /// <returns>The first- and second-jump kernels. Both vanish to order two at the window boundary.</returns>
    /// <remarks>A correction window can reach a rail only through a separate boundary limit. These kernels alone
    /// provide no certificate for the regularity of a corrected section or its contact with adjacent faces.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The displacement, width or knot side is invalid.</exception>
    /// <exception cref="ArithmeticException">At least one result exceeds the finite double range.</exception>
    public static (SmoothInteriorCorrectionJet FirstJump, SmoothInteriorCorrectionJet SecondJump) EvaluateKernels(
        double displacement, double width, SplineKnotSide side = SplineKnotSide.Right)
    {
        if (!double.IsFinite(displacement))
            throw new ArgumentOutOfRangeException(nameof(displacement));
        if (!(width > 0 && double.IsFinite(width)))
            throw new ArgumentOutOfRangeException(nameof(width));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        var distance = Math.Abs(displacement);
        if (distance >= width)
            return default;

        var fraction = distance / width;
        var remaining = 1 - fraction;
        var sign = displacement < 0 || (displacement == 0 && side == SplineKnotSide.Left) ? -1d : 1d;
        var value = (-remaining * remaining * remaining * ((3 + fraction) / 16)) * width;
        var first = sign * remaining * remaining * (2 + fraction) / 4;
        var second = (-.75 * (1 - fraction * fraction)) / width;
        var halfDisplacement = displacement / 2;
        var nextValue = halfDisplacement * value;
        var nextFirst = (value + displacement * first) / 2;
        var nextSecond = first + halfDisplacement * second;
        if (!double.IsFinite(value) || !double.IsFinite(first) || !double.IsFinite(second) ||
            !double.IsFinite(nextValue) || !double.IsFinite(nextFirst) || !double.IsFinite(nextSecond))
            throw new ArithmeticException("A compact correction jet exceeds the finite double range.");
        return (new(value, first, second), new(nextValue, nextFirst, nextSecond));
    }
}
