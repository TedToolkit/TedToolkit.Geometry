// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smgu_SignedCurvature and smgu_FrenetFromDerivatives in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>One curve evaluation with its parametric derivatives.</summary>
/// <param name="Position">The evaluated point.</param>
/// <param name="FirstDerivative">The first derivative with respect to the curve parameter.</param>
/// <param name="SecondDerivative">The second derivative with respect to the curve parameter.</param>
/// <param name="ThirdDerivative">The third derivative, or null when unavailable.</param>
public readonly record struct CurveDerivatives3d(
    Point3d Position, Vector3d FirstDerivative, Vector3d SecondDerivative, Vector3d? ThirdDerivative = null)
{
    /// <summary>Calculates curvature with a positive sign on the side of the supplied normal direction.</summary>
    /// <param name="positiveDirection">A finite nonzero reference direction. A zero dot product with the curvature vector gives the positive sign.</param>
    /// <param name="curvature">The signed curvature. A straight regular curve has curvature zero.</param>
    /// <returns>False at a stationary point, for invalid vectors, or if curvature exceeds the finite range.</returns>
    public bool TryGetSignedCurvature(Vector3d positiveDirection, out double curvature)
    {
        curvature = 0;
        if (!positiveDirection.TryNormalizeDirection(out var direction) ||
            !TryGetCurvature(out var tangent, out _, out var binormal, out _, out var magnitude))
            return false;

        curvature = binormal.Cross(tangent).Dot(direction) < 0 ? -magnitude : magnitude;
        return true;
    }

    /// <summary>Constructs the Frenet data from the available derivatives.</summary>
    /// <returns>False at a stationary point or when the data or result is non-finite.</returns>
    /// <remarks>A straight regular curve has a zero curvature vector and undefined principal normal, binormal, and torsion.</remarks>
    public bool TryGetFrenetFrame(out FrenetFrame3d frame)
    {
        frame = default;
        if (!Position.IsFinite || ThirdDerivative is { IsFinite: false } ||
            !TryGetCurvature(out var tangent, out var speed, out var binormal, out var crossLength, out var curvature))
            return false;

        double? torsion = null;
        if (curvature != 0 && ThirdDerivative is { } third)
        {
            var scale = third.MaximumMagnitude;
            var value = scale == 0 ? 0 : ScaledQuotient(binormal.Dot(third.Divide(scale)), scale,
                speed, SecondDerivative.MaximumMagnitude, crossLength);
            if (!double.IsFinite(value))
                return false;
            torsion = value;
        }

        var curvatureVector = binormal.Cross(tangent).Scale(curvature);
        if (!double.IsFinite(curvatureVector.Length))
            return false;

        frame = new(Position, tangent, speed, curvatureVector, torsion);
        return true;
    }

    internal bool TryGetCurvatureMagnitude(out double curvature) =>
        TryGetCurvature(out _, out _, out _, out _, out curvature);

    private bool TryGetCurvature(out Vector3d tangent, out double speed, out Vector3d binormal,
        out double crossLength, out double curvature)
    {
        tangent = binormal = default;
        crossLength = curvature = 0;
        speed = FirstDerivative.Length;
        if (!(speed > 0) || !double.IsFinite(speed) || !SecondDerivative.IsFinite)
            return false;

        var scaledFirst = FirstDerivative.Divide(FirstDerivative.MaximumMagnitude);
        var scaledSpeed = scaledFirst.Length;
        tangent = scaledFirst.Divide(scaledSpeed);
        var scale = SecondDerivative.MaximumMagnitude;
        if (scale == 0)
            return true;

        var cross = scaledFirst.Cross(SecondDerivative.Divide(scale)).Divide(scaledSpeed);
        crossLength = cross.Length;
        if (crossLength == 0)
            return true;

        binormal = cross.Divide(crossLength);
        curvature = ScaledQuotient(crossLength, scale, speed, speed);
        return double.IsFinite(curvature);
    }

    private static double ScaledQuotient(double coefficient, double numerator,
        double firstDenominator, double secondDenominator, double thirdDenominator = 1)
    {
        if (coefficient == 0)
            return 0;

        // Combine the exponents separately so neither speed squared nor a raw triple product is formed.
        var mantissa = Split(coefficient, out var coefficientPower) * Split(numerator, out var numeratorPower) /
            (Split(firstDenominator, out var firstPower) * Split(secondDenominator, out var secondPower) *
             Split(thirdDenominator, out var thirdPower));
        return Math.ScaleB(mantissa, coefficientPower + numeratorPower - firstPower - secondPower - thirdPower);
    }

    private static double Split(double value, out int exponent)
    {
        exponent = Math.ILogB(value);
        return Math.ScaleB(value, -exponent);
    }
}
