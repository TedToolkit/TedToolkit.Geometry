// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_PROJECTED_MAXIMIZE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Finds the farthest pairs after orthogonally projecting both splines onto the same plane.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">An orthogonal projection plane with a finite origin and finite nonzero normal.</param>
    /// <param name="options">The distance band, optional lower distance bound, and result selection.</param>
    /// <param name="interval">A closed interval on the first spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <returns>Discrete maxima and continuous ranges in descending projected distance and ascending parameter order.</returns>
    /// <remarks>The spatial witnesses retain their original parameters and sides. Range endpoints describe the
    /// bounds of the correspondence, which can vary nonlinearly between the endpoints.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or distance option is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairMaximum[] FindProjectedMaxima(BSplineCurve other, PlaneProjection3d projection,
        CurvePairMaximumOptions options = default, ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
        => FindPairExtrema(other, projection, new(options.DistanceTolerance, options.DistanceLimit, options.SingleResult, CurvePairObjective.Maximum),
            interval, otherInterval).Select(hit => new CurvePairMaximum(hit.Start, hit.End, hit.Distance, hit.HasIndependentParameters)).ToArray();
}
