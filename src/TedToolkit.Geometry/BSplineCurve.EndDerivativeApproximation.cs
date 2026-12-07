// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts knots_end_derivs and approx_end_derivs in SolidCore's crv_fit/p4.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Fits a clamped polynomial B-spline with a specified control count and endpoint derivatives.</summary>
    /// <param name="points">Finite points in traversal order. The first and last are interpolated.</param>
    /// <param name="controlPointCount">The requested number of controls, above the degree and at most the number of points.</param>
    /// <param name="curve">The least-squares fit on [0, 1] on success.</param>
    /// <param name="degree">The positive polynomial degree.</param>
    /// <param name="parameterization">The rule for assigning the sample parameters.</param>
    /// <param name="startDerivatives">Finite derivatives in increasing order starting with order one, each below the degree.</param>
    /// <param name="endDerivatives">Finite derivatives in increasing order starting with order one, each below the degree.</param>
    /// <returns>True if the constraints fit the requested control count and the system has a finite solution.</returns>
    /// <remarks>Derivatives use the generated parameter. There must be room for both endpoints and every derivative constraint.
    /// Consecutive coincident points can share a parameter in a distance-based fit.</remarks>
    /// <exception cref="ArgumentException">A point or derivative is nonfinite, or a derivative order is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree, control count or parameterization is invalid.</exception>
    public static bool TryApproximatePointsWithEndDerivatives(ReadOnlySpan<Point3d> points, int controlPointCount,
        [NotNullWhen(true)] out BSplineCurve? curve, int degree = 3,
        SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength,
        ReadOnlySpan<Vector3d> startDerivatives = default, ReadOnlySpan<Vector3d> endDerivatives = default)
    {
        curve = null;
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(degree);
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(controlPointCount);
        if (parameterization is not (SplineInterpolationParameterization.Uniform or
            SplineInterpolationParameterization.ChordLength or SplineInterpolationParameterization.Centripetal))
            throw new ArgumentOutOfRangeException(nameof(parameterization));
        ValidateDerivatives(startDerivatives, degree, nameof(startDerivatives));
        ValidateDerivatives(endDerivatives, degree, nameof(endDerivatives));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("Every approximation point must be finite.", nameof(points));
        if (controlPointCount <= degree || controlPointCount > points.Length ||
            controlPointCount < 2L + startDerivatives.Length + endDerivatives.Length ||
            (long)controlPointCount + degree + 1 > Array.MaxLength)
            return false;

        try
        {
            var sites = GetInterpolationParameters(points, parameterization, minimumChordLength: 0, allowRepeatedSites: true);
            var knots = ApproximationKnots(sites, controlPointCount, degree, startDerivatives.Length, endDerivatives.Length);
            SplineBasis.ValidateKnots(knots, degree, controlPointCount, nameof(points));
            curve = SolveApproximation(points, sites, degree, knots, startDerivatives, endDerivatives);
            return curve is not null;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        catch (ArgumentException)
        {
            return false;
        }
    }
}
