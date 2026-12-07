// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts maximum-continuity extension in NL_CrvAdv.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Continues the endpoint span to an exterior parameter with maximum continuity.</summary>
    /// <param name="parameter">A finite parameter outside the active domain, or an endpoint for a zero extension.</param>
    /// <returns>The extended curve in the original parameterization.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite or strictly inside the active domain.</exception>
    /// <exception cref="ArithmeticException">The extended knots or control net cannot be represented with finite values and positive weights.</exception>
    public BSplineCurve ExtendToParameter(double parameter)
    {
        if (!double.IsFinite(parameter) || (DomainStart < parameter && parameter < DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (parameter == DomainStart || parameter == DomainEnd)
            return this;

        return ContinueEndpoint(parameter, parameter < DomainStart);
    }

    private BSplineCurve ContinueEndpoint(double parameter, bool atStart)
    {
        if (!double.IsFinite(atStart ? _knots[^1] - parameter : parameter - _knots[0]))
            throw new ArithmeticException("The extended knot vector exceeds the finite parameter range.");

        var (knots, first, count, firstInSpan, targetStart) = SplineKnots.PrepareEndpoint(_knots, Degree, parameter, atStart);
        var points = _controlPoints.AsSpan(first, count).ToArray();
        var weights = _weights.Length == 0 ? [] : _weights.AsSpan(first, count).ToArray();
        ContinueEndSpan(firstInSpan, targetStart, knots, points, weights);
        return FromControlNet(Degree, points, knots, weights);
    }

    internal BSplineCurve ClampEndpoint(bool atStart)
    {
        var parameter = atStart ? DomainStart : DomainEnd;
        return (atStart ? _knots[0] : _knots[^1]) == parameter ? this : ContinueEndpoint(parameter, atStart);
    }

    private void ContinueEndSpan(int firstInSpan, int targetStart, double[] knots, Point3d[] points, double[] weights)
    {
        var controlCount = Degree + 1;
        var source = _controlPoints.AsSpan(firstInSpan, controlCount);
        ReadOnlySpan<double> sourceWeights = _weights.Length == 0 ? [] : _weights.AsSpan(firstInSpan, controlCount);
        var scale = ControlNetScale.Create(source, sourceWeights);
        Span<HomogeneousControl> original = controlCount <= 64 ? stackalloc HomogeneousControl[controlCount] : new HomogeneousControl[controlCount];
        Span<HomogeneousControl> work = controlCount <= 64 ? stackalloc HomogeneousControl[controlCount] : new HomogeneousControl[controlCount];
        for (var i = 0; i < controlCount; i++)
            original[i] = scale.Normalize(source[i], sourceWeights.IsEmpty ? 1 : sourceWeights[i]);

        // The controls of the continued span are its polynomial blossom evaluated at the new knot tuples.
        // The original span determines every de Boor denominator, which is strictly positive.
        for (var target = targetStart; target < targetStart + Degree; target++)
        {
            original.CopyTo(work);
            var control = SplineControlNet.Blossom(_knots, firstInSpan, knots.AsSpan(target + 1, Degree), work);
            var (point, weight) = scale.Restore(control);
            points[target] = point;
            if (!sourceWeights.IsEmpty)
                weights[target] = weight;
        }
    }
}
