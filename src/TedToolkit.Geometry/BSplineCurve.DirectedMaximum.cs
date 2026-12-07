// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_DIRECTED_MAXIMIZE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls selection of farthest curve pairs.</summary>
/// <param name="DistanceTolerance">The finite nonnegative distance band below the best result.</param>
/// <param name="DistanceLimit">An optional finite nonnegative lower bound, reduced by the tolerance.</param>
/// <param name="SingleResult">Whether to keep only the best result, breaking exact ties by parameter order.</param>
public readonly record struct CurvePairMaximumOptions(double DistanceTolerance = 0, double? DistanceLimit = null,
    bool SingleResult = false);

/// <summary>A maximum with one spatial witness pair or the endpoints of a continuous solution.</summary>
/// <param name="Start">The point solution or the first pair of a range.</param>
/// <param name="End">The point solution or the final pair of a range. The second parameter can decrease.</param>
/// <param name="Distance">The nonnegative distance measured by the query.</param>
/// <param name="HasIndependentParameters">Whether each parameter can vary independently throughout its interval.</param>
public readonly record struct CurvePairMaximum(CurvePairWitness Start, CurvePairWitness End, double Distance,
    bool HasIndependentParameters = false)
{
    /// <summary>Gets whether at least one parameter spans a range.</summary>
    public bool IsRange => Start.FirstParameter != End.FirstParameter || Start.SecondParameter != End.SecondParameter;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds the longest projected connectors parallel to a given line direction.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">An orthogonal projection plane.</param>
    /// <param name="direction">A finite direction with a nonzero in-plane component.</param>
    /// <param name="options">The distance band, optional lower distance bound, and result selection.</param>
    /// <param name="interval">A closed interval on the first spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <returns>The matching maxima in descending distance and ascending parameter order.</returns>
    /// <remarks>
    /// The direction is projected and normalized. Connectors can point either way.
    /// A range gives original spatial witnesses at both ends of a continuous equal-distance solution.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The intervals or distance options are invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairMaximum[] FindDirectedMaxima(BSplineCurve other, PlaneProjection3d projection, Vector3d direction,
        CurvePairMaximumOptions options = default, ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
        => FindDirectedExtrema(other, projection, direction,
            new(options.DistanceTolerance, options.DistanceLimit, options.SingleResult, DirectedPairObjective.Maximum), interval, otherInterval)
            .Select(result => new CurvePairMaximum(result.Start, result.End, result.Distance, result.HasIndependentParameters)).ToArray();
}
