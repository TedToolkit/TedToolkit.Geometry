// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvExtractCrvSeg and N_BasisReparam in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Moves the start of a closed spline to an interior parameter.</summary>
    /// <param name="start">A parameter strictly inside the active interval.</param>
    /// <returns>The original tail followed by the original head shifted by one period.</returns>
    /// <remarks>The old seam becomes an interior knot. A polynomial curve keeps its unweighted representation.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The new start is outside the open domain.</exception>
    /// <exception cref="InvalidOperationException">The original endpoints have a gap outside homogeneous rounding.</exception>
    /// <exception cref="ArithmeticException">The new knot or control net exceeds double precision.</exception>
    public BSplineCurve MoveSeam(double start)
    {
        if (!(DomainStart < start && start < DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(start), "The new seam must lie inside the active domain.");
        var rotated = ToHomogeneousCurve().MoveSeam(start);
        if (!rotated.TryToBSplineCurve(out var result))
            throw new ArithmeticException("The rotated curve has no finite Cartesian control net.");
        return _weights.Length == 0 ? FromControlNet(Degree, result.ControlPoints, result.Knots) : result;
    }

    /// <summary>Extracts a subcurve in the original parameterization and clamps both cut ends.</summary>
    /// <param name="interval">A finite interval of positive width within the active domain.</param>
    /// <returns>A curve that agrees with the source on the interval, taking both boundary values from inside the interval.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The interval is empty, degenerate, or outside the active domain.</exception>
    /// <exception cref="ArithmeticException">An exposed endpoint cannot be represented with finite controls and positive weights.</exception>
    public BSplineCurve Extract(ParameterInterval interval)
    {
        var start = interval.Min;
        var end = interval.Max;
        if (!(DomainStart <= start && start < end && end <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval), "The extraction requires a positive interval inside the active domain.");

        // Split uses the right span at the lower bound and the left span at the upper bound.
        var result = start == DomainStart ? ClampEndpoint(atStart: true) : Split(start).Right;
        return end == DomainEnd ? result.ClampEndpoint(atStart: false) : result.Split(end).Left;
    }

    /// <summary>Affinely maps the active domain to a new interval without changing the control net.</summary>
    /// <param name="domain">The new interval with finite endpoints and finite positive width.</param>
    /// <returns>The reparameterized curve, or this instance when the domains are exactly equal.</returns>
    /// <remarks>
    /// Exterior knots on an unclamped curve receive the same affine map as the active knots.
    /// The first derivative is multiplied by the old domain width divided by the new domain width.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The new domain is invalid.</exception>
    /// <exception cref="ArithmeticException">The map would merge distinct knots or exceed the finite knot range.</exception>
    public BSplineCurve Reparameterize(ParameterInterval domain)
    {
        var targetWidth = domain.Max - domain.Min;
        if (!(targetWidth > 0 && double.IsFinite(targetWidth)))
            throw new ArgumentOutOfRangeException(nameof(domain), "The new domain requires a finite positive width.");

        var start = DomainStart;
        var end = DomainEnd;
        if (domain.Min == start && domain.Max == end)
            return this;

        var knots = new double[_knots.Length];
        SplineKnots.MapAffine(_knots, knots, start, end, domain);
        SplineKnots.ValidateMappedKnots(_knots, knots);
        return FromControlNet(Degree, _controlPoints, knots, _weights);
    }

    /// <summary>Maps each section's parameter width to its measured arc length.</summary>
    /// <param name="relativeTolerance">The finite positive relative length tolerance, at most one.</param>
    /// <returns>The reparameterized curve with a zero active start, or this instance when its knots already match.</returns>
    /// <remarks>
    /// Sections are separated by interior knots whose multiplicity is at least the degree.
    /// The map is affine within each section, with exterior knots following the nearest section.
    /// Control points and weights are preserved. Speed can vary within a section.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">A section length is zero or the length or mapped knot vector cannot be represented.</exception>
    public BSplineCurve ReparameterizeByArcLength(double relativeTolerance = 1e-8)
    {
        var knots = SplineArcLength.Reparameterize(_knots, Degree, relativeTolerance, GetArcLength);
        return _knots.AsSpan().SequenceEqual(knots) ? this : FromControlNet(Degree, _controlPoints, knots, _weights);
    }
}
