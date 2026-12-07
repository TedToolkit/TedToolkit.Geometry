// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SM_SO_DIRECTED_MINIMIZE in SmCurve::GlobalCurveSolve, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Finds the shortest projected connectors parallel to a given line direction.</summary>
    /// <param name="other">The second spline.</param>
    /// <param name="projection">An orthogonal projection plane.</param>
    /// <param name="direction">A finite vector with a nonzero in-plane component.</param>
    /// <param name="options">The distance band, optional upper distance bound, and result selection.</param>
    /// <param name="interval">A closed interval on the first spline, or null for its natural domain.</param>
    /// <param name="otherInterval">A closed interval on the second spline, or null for its natural domain.</param>
    /// <returns>The matching minima in distance and parameter order, with original spatial witnesses.</returns>
    /// <remarks>
    /// The direction is projected and normalized. Connectors can point either way and can have zero length.
    /// A positive distance tolerance selects minima within the band and expands the distance limit.
    /// Continuous equal distances can return paired intervals or independent contact parameters.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The other spline is null.</exception>
    /// <exception cref="ArgumentException">The projection or direction is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The intervals or distance options are invalid.</exception>
    /// <exception cref="ArithmeticException">The geometry or search cannot be resolved within double precision.</exception>
    public CurvePairMinimum[] FindDirectedMinima(BSplineCurve other, PlaneProjection3d projection, Vector3d direction,
        CurvePairMinimumOptions options = default, ParameterInterval? interval = null, ParameterInterval? otherInterval = null)
        => FindDirectedExtrema(other, projection, direction, new(options.DistanceTolerance, options.DistanceLimit, options.SingleResult),
            interval, otherInterval).Select(result => new CurvePairMinimum(result.Start, result.End, result.Distance,
                result.HasIndependentParameters)).ToArray();

    private CurvePairDistanceSolution[] FindDirectedExtrema(BSplineCurve other, PlaneProjection3d projection, Vector3d direction,
        DirectedExtremumOptions options, ParameterInterval? interval, ParameterInterval? otherInterval)
    {
        ArgumentNullException.ThrowIfNull(other);
        var a = ValidatePairInterval(this, interval, nameof(interval));
        var b = ValidatePairInterval(other, otherInterval, nameof(otherInterval));
        var normal = GetPointQueryNormal(projection);
        var metric = new PointQueryMetric(default, normal);
        if (!direction.TryNormalizeDirection(out var unit) || !metric.Measure(unit).TryNormalizeDirection(out var along))
            throw new ArgumentException("The direction must have a finite nonzero projection in the plane.", nameof(direction));
        if (!(options.DistanceTolerance >= 0 && double.IsFinite(options.DistanceTolerance)) ||
            options.DistanceLimit is { } limit && (!double.IsFinite(limit) ||
                (options.Objective != DirectedPairObjective.SignedMinimum && limit < 0)))
            throw new ArgumentOutOfRangeException(nameof(options));
        return new DirectedExtremumSearch(this, other, metric, new(normal.Cross(along), along), options).Run(a, b);
    }
}
