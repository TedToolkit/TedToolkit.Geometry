// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_CrvRemoveKnotsDerivConstraints and sm_CrvRemoveKnots in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Selects the endpoints whose derivatives a knot simplification preserves.</summary>
public enum KnotRemovalEndConstraints
{
    /// <summary>Preserves endpoint positions.</summary>
    None,

    /// <summary>Also preserves the requested derivatives at the start.</summary>
    Start,

    /// <summary>Also preserves the requested derivatives at the end.</summary>
    End,

    /// <summary>Also preserves the requested derivatives at both ends.</summary>
    Both,
}

public sealed partial class BSplineCurve
{
    private const int MaxRemovalBoundSubdivisions = 18;

    /// <summary>Removes interior knots while bounding deviation from this spline at corresponding parameters.</summary>
    /// <param name="tolerance">The finite nonnegative model-space deviation allowed for the entire simplification.</param>
    /// <param name="derivativeOrder">The highest derivative to preserve at the selected ends. Zero preserves positions.</param>
    /// <param name="ends">The endpoints where derivative constraints apply.</param>
    /// <returns>The resulting curve and the number of interior knot copies removed. A no-op returns this instance.</returns>
    /// <remarks>
    /// The search prefers the smallest homogeneous removal residual. Each candidate must satisfy
    /// a spanwise deviation bound against the original input. Accepted edits keep the degree and
    /// parameter domain. A changed unclamped curve is returned with its active endpoints clamped.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance, derivative order, or endpoint selection is invalid.</exception>
    /// <exception cref="ArithmeticException">The active endpoint clamp or source refinement exceeds the available precision.</exception>
    public (BSplineCurve Curve, int RemovedCount) RemoveKnots(double tolerance = 5e-6, int derivativeOrder = 0,
        KnotRemovalEndConstraints ends = KnotRemovalEndConstraints.Both)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        ArgumentOutOfRangeException.ThrowIfNegative(derivativeOrder);
        if (!Enum.IsDefined(ends))
            throw new ArgumentOutOfRangeException(nameof(ends));
        if (_controlPoints.Length == Degree + 1)
            return (this, 0);

        var startOrder = ends is KnotRemovalEndConstraints.Start or KnotRemovalEndConstraints.Both ? derivativeOrder : 0;
        var endOrder = ends is KnotRemovalEndConstraints.End or KnotRemovalEndConstraints.Both ? derivativeOrder : 0;
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var current = IsClamped ? this : Extract(domain);
        var source = current.RefinePointQuerySpans(domain);
        var removed = 0;
        while (current._controlPoints.Length > Degree + 1)
        {
            BSplineCurve? best = null;
            var bestResidual = double.PositiveInfinity;
            var lastControl = current._controlPoints.Length - 1;
            for (var span = Degree + 1; span <= lastControl; span++)
            {
                var parameter = current._knots[span];
                while (span < lastControl && current._knots[span + 1] == parameter)
                    span++;
                // The last copy's index protects the controls and knots used by the endpoint jets.
                if (span - Degree <= startOrder || lastControl - span < endOrder)
                    continue;

                var (candidate, count) = current.RemoveKnotCore(parameter, double.MaxValue, 1, batch: true, out var residual);
                if (count == 0 || !(residual < bestResidual) || !source.FitsSplineDeviation(candidate, tolerance))
                    continue;

                best = candidate;
                bestResidual = residual;
                if (residual == 0)
                    break;
            }
            if (best is null)
                break;
            current = best;
            removed++;
        }
        return removed == 0 ? (this, 0) : (current, removed);
    }

    // The reference is already decomposed into Bézier spans. The candidate has its degree
    // and uses a subset of its knots.
    internal bool FitsSplineDeviation(BSplineCurve candidate, double tolerance)
    {
        try
        {
            var refined = RefineForDeviationComparison(candidate);
            var width = Degree + 1;
            for (var span = Degree; span < _controlPoints.Length; span++)
            {
                var lo = _knots[span];
                var hi = _knots[span + 1];
                if (lo == hi)
                    continue;
                var first = span - Degree;
                var otherFirst = refined is not null ? first : 0;
                // A removed full break requires independent limits from the same original span.
                var other = refined ?? candidate.Extract(new(lo, hi));
                ReadOnlySpan<double> sourceWeights = _weights.Length == 0 ? [] : _weights.AsSpan(first, width);
                ReadOnlySpan<double> otherWeights = other._weights.Length == 0 ? [] : other._weights.AsSpan(otherFirst, width);
                if (!FitsBezierDifference(_controlPoints.AsSpan(first, width), other._controlPoints.AsSpan(otherFirst, width),
                    sourceWeights, otherWeights, tolerance))
                    return false;
            }
            return true;
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }

    private BSplineCurve? RefineForDeviationComparison(BSplineCurve candidate)
    {
        var missing = new List<double>();
        var otherIndex = Degree + 1;
        for (var i = Degree + 1; i < _controlPoints.Length;)
        {
            var knot = _knots[i];
            var j = i + 1;
            while (j < _controlPoints.Length && _knots[j] == knot)
                j++;
            var start = otherIndex;
            while (otherIndex < candidate._controlPoints.Length && candidate._knots[otherIndex] == knot)
                otherIndex++;
            var copies = otherIndex - start;
            if (j - i > Degree && copies != j - i)
                return null;
            for (; copies < j - i; copies++)
                missing.Add(knot);
            i = j;
        }
        return missing.Count == 0 ? candidate : candidate.InsertSortedKnots(
            System.Runtime.InteropServices.CollectionsMarshal.AsSpan(missing), nameof(candidate));
    }

    private static bool FitsBezierDifference(ReadOnlySpan<Point3d> source, ReadOnlySpan<Point3d> candidate,
        ReadOnlySpan<double> sourceWeights, ReadOnlySpan<double> candidateWeights, double tolerance)
    {
        if (sourceWeights.SequenceEqual(candidateWeights))
        {
            var controls = new HomogeneousControl[source.Length];
            var scale = MaximumControlMagnitude(sourceWeights);
            for (var i = 0; i < controls.Length; i++)
            {
                var weight = sourceWeights.IsEmpty ? 1 : sourceWeights[i] / scale;
                controls[i] = new(source[i].OffsetFrom(candidate[i]).Scale(weight), weight);
            }
            return FitsDifferenceHull(controls, tolerance, MaxRemovalBoundSubdivisions);
        }

        // Write P(t) - Q(t) over the positive product Wp(t) Wq(t).
        var degree = source.Length - 1;
        var product = new HomogeneousControl[checked(2 * degree + 1)];
        var blend = new double[source.Length];
        var sourceScale = MaximumControlMagnitude(sourceWeights);
        var candidateScale = MaximumControlMagnitude(candidateWeights);
        for (var k = 0; k < product.Length; k++)
        {
            var first = FillProductWeights(degree, degree, k, blend, out var count);
            var numerator = default(Vector3d);
            var denominator = 0.0;
            for (var i = 0; i < count; i++)
            {
                var a = first + i;
                var b = k - a;
                var wa = sourceWeights.IsEmpty ? 1d : sourceWeights[a] / sourceScale;
                var wb = candidateWeights.IsEmpty ? 1d : candidateWeights[b] / candidateScale;
                var weight = blend[i] * wa * wb;
                numerator = numerator.Add(source[a].OffsetFrom(candidate[b]).Scale(weight));
                denominator += weight;
            }
            product[k] = new(numerator, denominator);
        }
        return FitsDifferenceHull(product, tolerance, MaxRemovalBoundSubdivisions);
    }

    private static bool FitsDifferenceHull(HomogeneousControl[] controls, double tolerance, int remainingSplits)
    {
        if (!WithinBudget(controls[0]) || !WithinBudget(controls[^1]))
            return false;
        var within = true;
        for (var i = 1; i < controls.Length - 1; i++)
            within &= WithinBudget(controls[i]);
        if (within || remainingSplits == 0)
            return within;

        // Subdivision tightens the Cartesian convex-hull bound without estimating a maximum from samples.
        var left = new HomogeneousControl[controls.Length];
        var right = new HomogeneousControl[controls.Length];
        left[0] = controls[0];
        right[^1] = controls[^1];
        for (var level = 1; level < controls.Length; level++)
        {
            var last = controls.Length - level;
            for (var i = 0; i < last; i++)
                controls[i] = HomogeneousControl.Blend(controls[i], controls[i + 1], .5);
            left[level] = controls[0];
            right[last - 1] = controls[last - 1];
        }
        return FitsDifferenceHull(left, tolerance, remainingSplits - 1) &&
            FitsDifferenceHull(right, tolerance, remainingSplits - 1);

        bool WithinBudget(HomogeneousControl control) =>
            control.Weight > 0 && control.Numerator.Divide(control.Weight).Length <= tolerance;
    }
}
