// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_PROJECTED_MINIMIZE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Controls the selection of closest curve pairs.</summary>
/// <param name="DistanceTolerance">The finite nonnegative distance band above the best result.</param>
/// <param name="DistanceLimit">An optional finite nonnegative upper distance bound, expanded by the tolerance.</param>
/// <param name="SingleResult">Whether to return only the best solution.</param>
public readonly record struct CurvePairMinimumOptions(double DistanceTolerance = 0, double? DistanceLimit = null,
    bool SingleResult = false);

/// <summary>A parameter pair and its positions on the original curves.</summary>
/// <param name="FirstParameter">The parameter on the first curve.</param>
/// <param name="SecondParameter">The parameter on the second curve.</param>
/// <param name="FirstSide">The evaluation side on the first curve.</param>
/// <param name="SecondSide">The evaluation side on the second curve.</param>
/// <param name="FirstPoint">The original spatial point on the first curve.</param>
/// <param name="SecondPoint">The original spatial point on the second curve.</param>
public readonly record struct CurvePairWitness(double FirstParameter, double SecondParameter,
    SplineKnotSide FirstSide, SplineKnotSide SecondSide, Point3d FirstPoint, Point3d SecondPoint);

/// <summary>A minimum with one witness or with the endpoints of a continuum of witnesses.</summary>
/// <param name="Start">The point solution or the first pair of a range.</param>
/// <param name="End">The point solution or the final pair of a range. The second parameter can decrease.</param>
/// <param name="Distance">The nonnegative distance measured by the query.</param>
/// <param name="HasIndependentParameters">Whether each parameter can vary independently throughout its interval.</param>
public readonly record struct CurvePairMinimum(CurvePairWitness Start, CurvePairWitness End, double Distance,
    bool HasIndependentParameters = false)
{
    /// <summary>Gets whether at least one solution parameter spans a range.</summary>
    public bool IsRange => Start.FirstParameter != End.FirstParameter || Start.SecondParameter != End.SecondParameter;
}

public sealed partial class BSplineCurve
{
    /// <summary>Finds the closest pairs after orthogonally projecting both splines onto the same plane.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">An orthogonal projection plane with a finite origin and finite nonzero normal.</param>
    /// <param name="options">The selection of ties, their distance band, and an optional distance bound.</param>
    /// <param name="interval">A closed interval on this spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the other spline, or null for its natural domain.</param>
    /// <returns>Discrete minima and supported minimum ranges, ordered by projected distance and then by parameters.</returns>
    /// <remarks>Range endpoints encode correspondence, which can vary nonlinearly between those endpoints.
    /// Spatial witnesses use the original spline parameterizations and retain their sides at a positional break.</remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">An interval or distance option is invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairMinimum[] FindProjectedMinima(BSplineCurve other, PlaneProjection3d projection,
        CurvePairMinimumOptions options = default, ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
        => FindPairExtrema(other, projection, new(options.DistanceTolerance, options.DistanceLimit, options.SingleResult),
            interval, otherInterval).Select(hit => new CurvePairMinimum(hit.Start, hit.End, hit.Distance, hit.HasIndependentParameters)).ToArray();

    private CurvePairDistanceSolution[] FindPairExtrema(BSplineCurve other, PlaneProjection3d? projection,
        CurvePairExtremumOptions options, ParameterInterval? interval, ParameterInterval? otherInterval)
    {
        ArgumentNullException.ThrowIfNull(other);
        var domain = ValidatePairInterval(this, interval, nameof(interval));
        var otherDomain = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        var normal = projection is { } plane ? GetPointQueryNormal(plane) : default;
        if (!(options.DistanceTolerance >= 0 && double.IsFinite(options.DistanceTolerance)) ||
            options.DistanceLimit is { } limit && !(limit >= 0 && double.IsFinite(limit)))
            throw new ArgumentOutOfRangeException(nameof(options));

        return new CurvePairExtremumSearch(this, other, normal, options).Run(domain, otherDomain);
    }
}
