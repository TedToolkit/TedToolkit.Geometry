// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCurve::RemoveCoincidentSections and SmBSplineCurve::Trim in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private const double CoincidenceTrimParameterZero = 1e-12;

    /// <summary>Trims this spline to the single subcurve selected by its self-coincidences.</summary>
    /// <param name="tolerance">The finite nonnegative model-space gap tolerance. The default is the native value of 100000.</param>
    /// <returns>A subcurve in the original parameterization, or this instance if no trim applies.</returns>
    /// <remarks>
    /// Isolated contacts have no effect. Touching opposite traversals form a single retraced interval.
    /// A coincidence at the original start or end trims that end. An interior coincidence interval
    /// is kept. Later ranges apply only if their proposed trim fits the remaining domain.
    /// A retrace that spans the entire domain leaves the spline intact.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is negative or nonfinite.</exception>
    /// <exception cref="ArithmeticException">An intersection or new endpoint cannot be represented.</exception>
    public BSplineCurve RemoveCoincidentSections(double tolerance = 100_000)
    {
        var overlaps = IntersectSelf(tolerance);
        var joined = JoinContinuousOverlaps(overlaps.LinearOverlaps.Concat(overlaps.CurvedOverlaps), this, this);
        var result = this;
        foreach (var overlap in joined)
        {
            var min = overlap.FirstParameters.Min;
            var max = overlap.FirstParameters.Max;
            // The native self-search represents a contiguous foldback by its outer bounds.
            if (overlap.SecondStartParameter > overlap.SecondEndParameter &&
                AreOverlapEndpointsAdjacent(this, max, overlap.SecondEndParameter, reversed: false))
                max = overlap.SecondStartParameter;

            if (ParameterInterval.Same(DomainStart, min))
                (min, max) = (max, result.DomainEnd);
            else if (ParameterInterval.Same(DomainEnd, max))
                (min, max) = (result.DomainStart, min);

            result = result.ApplyCoincidenceTrim(min, max);
        }
        return result;
    }

    private BSplineCurve ApplyCoincidenceTrim(double min, double max)
    {
        if (max - min < CoincidenceTrimParameterZero ||
            (min <= DomainStart + CoincidenceTrimParameterZero && max >= DomainEnd - CoincidenceTrimParameterZero))
            return this;

        var snapMin = 100 * CoincidenceTrimParameterZero * (1 + Math.Abs(min));
        var snapMax = 100 * CoincidenceTrimParameterZero * (1 + Math.Abs(max));
        if ((min < DomainStart && DomainStart - min >= snapMin) ||
            (max > DomainEnd && max - DomainEnd >= snapMax))
            return this;

        var snappedMin = Math.Max(min, DomainStart);
        var snappedMax = Math.Min(max, DomainEnd);
        foreach (var knot in _knots.AsSpan(Degree, _controlPoints.Length - Degree + 1))
        {
            if (Math.Abs(knot - snappedMin) < snapMin)
                snappedMin = knot;
            if (Math.Abs(knot - snappedMax) < snapMax)
            {
                snappedMax = knot;
                break;
            }
            if (knot > snappedMax + snapMax)
                break;
        }

        if (snappedMax - snappedMin >= snapMin + snapMax)
            (min, max) = (snappedMin, snappedMax);

        return DomainStart <= min && min < max && max <= DomainEnd &&
            (DomainStart != min || DomainEnd != max) ? Extract(new(min, max)) : this;
    }
}
