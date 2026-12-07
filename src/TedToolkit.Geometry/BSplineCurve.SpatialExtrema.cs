// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_MINIMIZE and SM_SO_MAXIMIZE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Finds the closest pairs on two splines in three-dimensional space.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="options">The distance band, optional upper distance bound, and result selection.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <returns>Discrete minima and continuous ranges ordered by increasing distance and then by parameters.</returns>
    /// <remarks>Witnesses retain their original parameters and knot sides. Range endpoints describe the
    /// bounds of the correspondence, which can vary nonlinearly between the endpoints.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or distance option is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairMinimum[] FindMinima(BSplineCurve other, CurvePairMinimumOptions options = default,
        ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
        => FindPairExtrema(other, null, new(options.DistanceTolerance, options.DistanceLimit, options.SingleResult),
            interval, otherInterval).Select(hit => new CurvePairMinimum(hit.Start, hit.End, hit.Distance, hit.HasIndependentParameters)).ToArray();

    /// <summary>Finds the farthest pairs on two splines in three-dimensional space.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="options">The distance band, optional lower distance bound, and result selection.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <returns>Discrete maxima and continuous ranges ordered by decreasing distance and then by parameters.</returns>
    /// <remarks>Witnesses retain their original parameters and knot sides. Range endpoints describe the
    /// bounds of the correspondence, which can vary nonlinearly between the endpoints.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or distance option is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairMaximum[] FindMaxima(BSplineCurve other, CurvePairMaximumOptions options = default,
        ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
        => FindPairExtrema(other, null, new(options.DistanceTolerance, options.DistanceLimit, options.SingleResult, CurvePairObjective.Maximum),
            interval, otherInterval).Select(hit => new CurvePairMaximum(hit.Start, hit.End, hit.Distance, hit.HasIndependentParameters)).ToArray();
}
