// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts SmOffsetCurve in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A bounded directional offset of a spatial curve.</summary>
/// <remarks>
/// Positive distance follows the source tangent crossed with the reference normal.
/// Reversing parameterization retains the offset trace and changes traversal.
/// </remarks>
public sealed partial class OffsetCurve3d : ICurve3d
{
    private readonly CurveParameterMap _map;
    private readonly Vector3d _crossNormal;

    /// <summary>Creates a directional offset over a finite portion of the source.</summary>
    /// <param name="sourceCurve">The source curve. Its natural domain and geometry must remain stable while retained.</param>
    /// <param name="normal">A finite nonzero direction that determines the offset side.</param>
    /// <param name="distance">The finite signed offset distance. Zero preserves the source even at a stationary point.</param>
    /// <param name="interval">A source interval of finite positive width. Null uses the source's entire domain.</param>
    /// <exception cref="ArgumentNullException">The source is null.</exception>
    /// <exception cref="ArgumentException">The normal is invalid or the source would exceed the supported geometry nesting depth.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The distance or interval is invalid.</exception>
    public OffsetCurve3d(ICurve3d sourceCurve, Vector3d normal, double distance, ParameterInterval? interval = null)
    {
        ArgumentNullException.ThrowIfNull(sourceCurve);
        GeometryDepth = GeometryNesting.Include(sourceCurve, nameof(sourceCurve));
        if (!normal.TryNormalizeDirection(out var unit))
            throw new ArgumentException("A finite nonzero normal is required.", nameof(normal));
        ValidateDistance(distance);
        var domain = interval ?? ParameterInterval.FromEndpoints(sourceCurve.DomainStart, sourceCurve.DomainEnd);
        ValidateInterval(domain, sourceCurve.DomainStart, sourceCurve.DomainEnd, nameof(interval));
        SourceCurve = sourceCurve;
        Normal = unit;
        Distance = distance;
        Domain = domain;
        // A power-of-two normalization keeps collinear components proportional in the cross product.
        var power = -Math.ILogB(normal.MaximumMagnitude);
        _crossNormal = new(Math.ScaleB(normal.X, power), Math.ScaleB(normal.Y, power), Math.ScaleB(normal.Z, power));
        _map = new(sourceCurve, domain, domain, reversed: false);
    }

    private OffsetCurve3d(OffsetCurve3d original, double distance, ParameterInterval domain, CurveParameterMap map)
    {
        GeometryDepth = original.GeometryDepth;
        SourceCurve = original.SourceCurve;
        Normal = original.Normal;
        Distance = distance;
        Domain = domain;
        _crossNormal = original._crossNormal;
        _map = map;
    }

    /// <summary>The source curve in its original orientation.</summary>
    public ICurve3d SourceCurve { get; }

    internal int GeometryDepth { get; }

    /// <summary>The unit reference normal.</summary>
    public Vector3d Normal { get; }

    /// <summary>The signed distance relative to the original source traversal.</summary>
    public double Distance { get; }

    /// <summary>The active interval in offset parameters.</summary>
    public ParameterInterval Domain { get; }

    /// <summary>The active span in original source parameters.</summary>
    public ParameterInterval SourceInterval => new(_map.ToSource(Domain.Min), _map.ToSource(Domain.Max));

    /// <summary>Whether increasing offset parameters follow decreasing source parameters.</summary>
    public bool IsReversed => _map.Reversed;

    /// <inheritdoc/>
    public double DomainStart => Domain.Min;

    /// <inheritdoc/>
    public double DomainEnd => Domain.Max;

    /// <summary>Returns the offset with a different signed distance on the same parameter interval.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The distance is nonfinite.</exception>
    public OffsetCurve3d WithDistance(double distance)
    {
        ValidateDistance(distance);
        return new(this, distance, Domain, _map);
    }

    /// <summary>Selects a positive-width subinterval while preserving the current parameter mapping.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The interval has zero width or extends beyond the current domain.</exception>
    public OffsetCurve3d Trim(ParameterInterval interval)
    {
        ValidateInterval(interval, DomainStart, DomainEnd, nameof(interval));
        return new(this, Distance, interval, _map);
    }

    /// <summary>Reverses traversal within the active interval and keeps the original offset side.</summary>
    /// <exception cref="ArithmeticException">The reflected parameter grid cannot represent the source interval or its distinct knots.</exception>
    public OffsetCurve3d Reverse()
    {
        var source = SourceInterval;
        if (!(source.Length > 0))
            throw new ArithmeticException("The active interval cannot be reflected on the source grid.");
        return new(this, Distance, Domain, new(SourceCurve, source, Domain, !_map.Reversed));
    }

    /// <summary>Gets sorted distinct active source knots in offset parameters, including both interval ends.</summary>
    /// <param name="interval">An optional inclusive filter. It can extend outside the offset domain.</param>
    /// <exception cref="ArgumentOutOfRangeException">The filter endpoints are nonfinite or reversed.</exception>
    public double[] GetKnots(ParameterInterval? interval = null)
    {
        var domain = interval ?? Domain;
        if (domain.IsInitial)
            return [];
        if (!(domain.Min <= domain.Max && double.IsFinite(domain.Min) && double.IsFinite(domain.Max)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var knots = new List<double>();
        if (domain.Contains(DomainStart))
            knots.Add(DomainStart);
        foreach (var parameter in _map.MappedKnots)
            if (DomainStart < parameter && parameter < DomainEnd && domain.Contains(parameter))
                knots.Add(parameter);
        if (domain.Contains(DomainEnd))
            knots.Add(DomainEnd);
        return knots.ToArray();
    }

    /// <summary>Gets the active knots and the multiplicities carried by the source spline.</summary>
    /// <param name="interval">An optional inclusive filter in offset parameters.</param>
    /// <returns>Knots in increasing order. A trim boundary or a source without a spline knot vector has multiplicity zero.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The filter endpoints are nonfinite or reversed.</exception>
    public (double Parameter, int Multiplicity)[] GetKnotsWithMultiplicity(ParameterInterval? interval = null)
    {
        var parameters = GetKnots(interval);
        var result = new (double Parameter, int Multiplicity)[parameters.Length];
        for (var i = 0; i < parameters.Length; i++)
            result[i] = (parameters[i], ReadSourceMultiplicity(parameters[i]));
        return result;
    }

    private int ReadSourceMultiplicity(double parameter)
    {
        var sourceParameter = _map.ToSource(parameter);
        if (SourceCurve is OffsetCurve3d nested)
            return nested.ReadSourceMultiplicity(sourceParameter);

        ReadOnlySpan<double> knots = SourceCurve switch
        {
            BSplineCurve spline => spline.Knots,
            HomogeneousBSplineCurve spline => spline.Knots,
            _ => [],
        };
        return SplineBasis.ReadKnotMultiplicity(knots, sourceParameter);
    }

    /// <summary>Tests whether the interval's sampled displacement and speed are within the distance tolerance.</summary>
    /// <param name="tolerance">A finite nonnegative distance. A coordinate-scaled floor applies near zero.</param>
    /// <param name="interval">A closed subinterval of the offset domain. Null uses the full domain.</param>
    /// <returns>True for a point interval, or if the end displacement and three width-scaled speed samples meet the tolerance
    /// and the interior sample lies within tolerance of the start.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance or interval is invalid.</exception>
    /// <exception cref="ArithmeticException">A required position or tangent is undefined or cannot be represented.</exception>
    public bool IsDegenerate(double tolerance = 1e-12, ParameterInterval? interval = null)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        var cut = interval ?? Domain;
        if (!(DomainStart <= cut.Min && cut.Min <= cut.Max && cut.Max <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(interval));
        if (cut.Length == 0)
            return true;
        var first = EvaluateWithDerivative(cut.Min, SplineKnotSide.Right);
        var last = EvaluateWithDerivative(cut.Max, SplineKnotSide.Left);
        var limit = Math.Max(tolerance, 1e-12 * (1 + first.Point.MaximumMagnitude));
        if (!(last.Point.OffsetFrom(first.Point).Length < limit) ||
            first.Derivative.Scale(cut.Length).Length > limit || last.Derivative.Scale(cut.Length).Length > limit)
            return false;
        var interior = EvaluateWithDerivative(cut.Evaluate(.4567));
        return interior.Derivative.Scale(cut.Length).Length <= limit && interior.Point.OffsetFrom(first.Point).Length <= limit;
    }

    internal void ValidateFiniteProjection(ParameterInterval interval)
    {
        var source = new ParameterInterval(_map.ToSource(interval.Min), _map.ToSource(interval.Max));
        if (source.Length > 0)
            CurveApproximation.ValidateFiniteProjection(SourceCurve, source);
    }

    private static void ValidateDistance(double distance)
    {
        if (!double.IsFinite(distance))
            throw new ArgumentOutOfRangeException(nameof(distance));
    }

    private static void ValidateInterval(ParameterInterval interval, double start, double end, string name)
    {
        if (!(start <= interval.Min && interval.Min < interval.Max && interval.Max <= end && double.IsFinite(interval.Length)))
            throw new ArgumentOutOfRangeException(name, "A finite positive-width interval contained in the source domain is required.");
    }
}
