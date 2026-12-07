// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Resolves a tolerant trim without editing the spline or removing any spans.</summary>
    /// <param name="interval">The requested finite interval of positive width.</param>
    /// <param name="zoneTolerance">The finite, nonnegative model-space tolerance for detecting short spans.</param>
    /// <returns>The effective interval. A request covering the active domain returns that domain.</returns>
    /// <exception cref="ArgumentOutOfRangeException">An endpoint is beyond its snap allowance, or a value is invalid.</exception>
    /// <exception cref="ArithmeticException">A knot's adjacent control net cannot be evaluated.</exception>
    public ParameterInterval GetTrimInterval(ParameterInterval interval, double zoneTolerance = SplineTrim.DefaultZoneTolerance) =>
        ResolveTrim(interval, zoneTolerance, planar: false).Interval;

    /// <summary>Trims to the effective interval and removes short degenerate spans when the end-span rule applies.</summary>
    /// <remarks>Rational short spans are retained unless they collapse to a pole. Exact slicing is available through <see cref="Extract"/>.</remarks>
    /// <inheritdoc cref="GetTrimInterval" path="/param | /exception"/>
    /// <returns>The trimmed curve, or this instance when the trim covers the active domain.</returns>
    public BSplineCurve Trim(ParameterInterval interval, double zoneTolerance = SplineTrim.DefaultZoneTolerance) =>
        Trim(interval, zoneTolerance, planar: false, preserveShortSpans: false);

    /// <summary>Finds intervals whose Cartesian arc length is at most the supplied tolerance.</summary>
    /// <param name="tolerance">The finite nonnegative length threshold in model units.</param>
    /// <returns>The intervals in parameter order, merging consecutive spans that together fit within the tolerance.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The arc length cannot be evaluated.</exception>
    public ParameterInterval[] GetDegenerateSpans(double tolerance) =>
        SplineDegenerateSpans.Find(ToHomogeneousCurve(), tolerance);

    /// <summary>Removes degenerate spans while retaining the curve's domain and endpoint positions.</summary>
    /// <inheritdoc cref="GetDegenerateSpans" path="/param | /exception"/>
    /// <returns>The edited spline and the number of removed intervals, or this instance and zero when no edit applies.</returns>
    /// <remarks>Retained pieces can be reparameterized. Full-multiplicity positional breaks are preserved.</remarks>
    public (BSplineCurve Curve, int RemovedCount) RemoveDegenerateSpans(double tolerance)
    {
        var (curve, count) = SplineDegenerateSpans.Remove(ToHomogeneousCurve(), tolerance);
        if (count == 0)
            return (this, 0);
        if (!curve.TryToBSplineCurve(out var result))
            throw new ArithmeticException("The reduced curve has no finite Cartesian control net.");
        return (_weights.Length == 0 ? FromControlNet(Degree, result.ControlPoints, result.Knots) : result, count);
    }

    internal SplineTrim.TrimRange ResolveTrim(ParameterInterval interval, double zoneTolerance, bool planar) =>
        SplineTrim.Resolve(this, _knots, Degree, interval, zoneTolerance, rationalModel: !planar && _weights.Length != 0);

    internal BSplineCurve Trim(ParameterInterval interval, double zoneTolerance, bool planar, bool preserveShortSpans)
    {
        var trim = ResolveTrim(interval, zoneTolerance, planar);
        if (trim.Interval.Min == DomainStart && trim.Interval.Max == DomainEnd)
            return this;
        var result = Extract(trim.Interval);
        return SplineTrim.NeedsCleanup(result, result.Knots, Degree, trim, _weights.Length != 0, preserveShortSpans)
            ? result.RemoveDegenerateSpans(zoneTolerance).Curve : result;
    }
}
