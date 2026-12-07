// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_SIGNED_DIRECTED_MINIMIZE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls selection of signed longitudinal minima on aligned curve pairs.</summary>
/// <param name="DistanceTolerance">The finite nonnegative distance band above the best signed distance.</param>
/// <param name="DistanceLimit">An optional finite signed upper bound, expanded by the tolerance.</param>
/// <param name="SingleResult">Whether to keep only the best result, breaking exact ties by parameter order.</param>
public readonly record struct CurvePairSignedMinimumOptions(double DistanceTolerance = 0, double? DistanceLimit = null,
    bool SingleResult = false);

/// <summary>A signed minimum with one original witness pair or a continuous range of pairs.</summary>
/// <param name="Start">The point solution or the first pair of a range.</param>
/// <param name="End">The point solution or the final pair of a range. The second parameter can decrease.</param>
/// <param name="SignedDistance">The signed projection of the connector from the first witness to the second.</param>
/// <param name="HasIndependentParameters">Whether each parameter can vary independently throughout its interval.</param>
public readonly record struct CurvePairSignedMinimum(CurvePairWitness Start, CurvePairWitness End, double SignedDistance,
    bool HasIndependentParameters = false)
{
    /// <summary>Gets the magnitude of the signed distance.</summary>
    public double Distance => Math.Abs(SignedDistance);

    /// <summary>Gets whether at least one parameter spans a range.</summary>
    public bool IsRange => Start.FirstParameter != End.FirstParameter || Start.SecondParameter != End.SecondParameter;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds aligned projected connectors with the smallest signed longitudinal separation.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">An orthogonal projection plane.</param>
    /// <param name="direction">A finite vector with a nonzero in-plane component.</param>
    /// <param name="options">The signed distance band, optional upper bound, and result selection.</param>
    /// <param name="interval">A closed interval on the first spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <returns>Aligned minima in ascending signed distance and parameter order, with original spatial witnesses.</returns>
    /// <remarks>
    /// The direction is projected and normalized. The signed distance is positive when the connector
    /// from the first curve to the second points along that direction. Reversing the direction reverses
    /// each candidate's sign and can select a different minimum.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The intervals or distance options are invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairSignedMinimum[] FindSignedDirectedMinima(BSplineCurve other, PlaneProjection3d projection, Vector3d direction,
        CurvePairSignedMinimumOptions options = default, ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
        => FindDirectedExtrema(other, projection, direction,
            new(options.DistanceTolerance, options.DistanceLimit, options.SingleResult, DirectedPairObjective.SignedMinimum),
            interval, otherInterval)
            .Select(result => new CurvePairSignedMinimum(result.Start, result.End, result.SignedDistance,
                result.HasIndependentParameters)).ToArray();
}
