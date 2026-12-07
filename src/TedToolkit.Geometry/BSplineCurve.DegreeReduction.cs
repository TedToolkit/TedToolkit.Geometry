// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvReduceDegreeOnce and N_BezReduceDegree in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Lowers the spline degree while bounding deviation at corresponding parameters.</summary>
    /// <param name="tolerance">The finite, nonnegative model-space deviation allowed from this curve.</param>
    /// <param name="asFarAsPossible">Whether to attempt additional reductions down to degree one. This mode returns the original curve when the tolerance is zero.</param>
    /// <returns>The lowest accepted curve and the number of degrees removed. A failed first step returns this instance and zero.</returns>
    /// <remarks>
    /// Each step reduces the degree by one and removes one copy of every distinct knot.
    /// A successful reduction on an unclamped input clamps its active endpoints. Existing
    /// full-multiplicity breaks keep both one-sided values. The tolerance is checked against
    /// this curve over the entire active domain, including when several degrees are removed.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is invalid.</exception>
    public (BSplineCurve Curve, int ReducedDegrees) ReduceDegree(double tolerance, bool asFarAsPossible = false)
    {
        if (!(tolerance >= 0 && double.IsFinite(tolerance)))
            throw new ArgumentOutOfRangeException(nameof(tolerance));
        if (Degree == 1 || asFarAsPossible && tolerance == 0)
            return (this, 0);

        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var current = this;
        try
        {
            var clamped = IsClamped ? this : Extract(domain);
            var source = clamped.RefinePointQuerySpans(domain);
            var candidate = clamped.ReduceDegreeOnce(source);
            while (candidate is not null && source.FitsSplineDeviation(candidate.ElevateDegree(Degree), tolerance))
            {
                current = candidate;
                if (!asFarAsPossible || current.Degree == 1)
                    break;
                candidate = current.ReduceDegreeOnce(current.RefinePointQuerySpans(domain));
            }
        }
        catch (ArithmeticException)
        {
            // An unrepresentable candidate leaves the last verified curve available to the caller.
        }
        return (current, Degree - current.Degree);
    }

    internal BSplineCurve? CreateDegreeReductionCandidate()
    {
        var domain = new ParameterInterval(DomainStart, DomainEnd);
        var clamped = IsClamped ? this : Extract(domain);
        return clamped.ReduceDegreeOnce(clamped.RefinePointQuerySpans(domain));
    }

    private BSplineCurve? ReduceDegreeOnce(BSplineCurve bezier)
    {
        var reduced = bezier.ReduceBezierSpans();
        for (var index = Degree + 1; index < _controlPoints.Length;)
        {
            var knot = _knots[index];
            var end = index + 1;
            while (end < _controlPoints.Length && _knots[end] == knot)
                end++;
            var targetMultiplicity = end - index - 1;
            // Preserve full knot blocks and remove the temporary isolation copies at continuous joins.
            if (targetMultiplicity < Degree)
            {
                for (var copies = Degree - 1; copies > targetMultiplicity; copies--)
                {
                    var (candidate, removed) = reduced.RemoveKnotCore(knot, double.MaxValue, 1, batch: true, out _);
                    if (removed == 0)
                        return null;
                    reduced = candidate;
                }
            }
            index = end;
        }
        return reduced;
    }

    private BSplineCurve ReduceBezierSpans()
    {
        var spanCount = 0;
        for (var i = Degree; i < _controlPoints.Length; i++)
            if (_knots[i] < _knots[i + 1])
                spanCount++;

        var points = new Point3d[_controlPoints.Length - spanCount];
        var weights = _weights.Length == 0 ? [] : new double[points.Length];
        var knots = new double[points.Length + Degree];
        var input = new HomogeneousControl[Degree + 1];
        var output = new HomogeneousControl[Degree];
        var pointIndex = 0;
        var knotIndex = 0;
        var precedingSpan = -1;
        for (var span = Degree; span < _controlPoints.Length; span++)
        {
            var start = _knots[span];
            if (start == _knots[span + 1])
                continue;
            var shared = precedingSpan >= 0 && span - precedingSpan == Degree;
            var firstControl = span - Degree;
            var spanPoints = _controlPoints.AsSpan(firstControl, Degree + 1);
            ReadOnlySpan<double> spanWeights = weights.Length == 0 ? [] : _weights.AsSpan(firstControl, Degree + 1);
            var scale = ControlNetScale.Create(spanPoints, spanWeights);
            for (var i = 0; i <= Degree; i++)
                input[i] = scale.Normalize(spanPoints[i], spanWeights.IsEmpty ? 1 : spanWeights[i]);
            SplineControlNet.ReduceBezier<HomogeneousControl>(input, output);

            var multiplicity = shared ? Degree - 1 : Degree;
            knots.AsSpan(knotIndex, multiplicity).Fill(start);
            knotIndex += multiplicity;
            for (var i = shared ? 1 : 0; i < Degree; i++)
            {
                var endpoint = i == 0 ? 0 : Degree;
                var (point, weight) = i == 0 || i == Degree - 1
                    ? (spanPoints[endpoint], spanWeights.IsEmpty ? 1 : spanWeights[endpoint])
                    : scale.Restore(output[i]);
                points[pointIndex] = point;
                if (weights.Length > 0)
                    weights[pointIndex] = weight;
                pointIndex++;
            }
            precedingSpan = span;
        }
        if (pointIndex != points.Length || knotIndex != knots.Length - Degree)
            throw new ArithmeticException("Bézier span assembly produced an inconsistent control count.");
        knots.AsSpan(knotIndex).Fill(DomainEnd);
        return FromControlNet(Degree - 1, points, knots, weights);
    }
}
