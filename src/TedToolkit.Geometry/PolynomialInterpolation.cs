// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmIntegrator::PolynomialInterpolation, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Evaluates an interpolating polynomial using Neville's algorithm.</summary>
public static class PolynomialInterpolation
{
    private const int MaximumSampleCount = 1000;

    /// <summary>Evaluates the polynomial passing through the supplied samples.</summary>
    /// <param name="parameters">From 1 through 1000 distinct sample parameters in any order.</param>
    /// <param name="samples">One value per sample parameter.</param>
    /// <param name="parameter">The evaluation parameter.</param>
    /// <param name="value">The interpolated value on success, or zero on failure.</param>
    /// <param name="lastCorrection">The last additive correction on success, or zero for a single sample or on failure.</param>
    /// <returns>Whether the samples and evaluation parameter produce a finite interpolant.</returns>
    public static bool TryEvaluate(ReadOnlySpan<double> parameters, ReadOnlySpan<double> samples, double parameter,
        out double value, out double lastCorrection)
    {
        value = lastCorrection = 0.0;
        var size = parameters.Length;
        if (size is 0 or > MaximumSampleCount || samples.Length != size || !double.IsFinite(parameter))
            return false;

        Span<double> workspace = size <= 64 ? stackalloc double[2 * size] : new double[2 * size];
        var upper = workspace[..size];
        var lower = workspace[size..];
        var nearest = 0;
        var distance = double.PositiveInfinity;
        for (var i = 0; i < size; i++)
        {
            var next = Math.Abs(parameter - parameters[i]);
            if (!double.IsFinite(next) || !double.IsFinite(samples[i]))
                return false;
            if (next < distance)
            {
                nearest = i;
                distance = next;
            }
            upper[i] = lower[i] = samples[i];
        }

        var result = samples[nearest];
        var correction = 0.0;
        for (var order = 1; order < size; order++)
        {
            var width = size - order;
            for (var i = 0; i < width; i++)
            {
                var first = parameters[i] - parameter;
                var last = parameters[i + order] - parameter;
                var denominator = first - last;
                if (denominator == 0.0 || !double.IsFinite(denominator))
                    return false;

                var fraction = (upper[i + 1] - lower[i]) / denominator;
                lower[i] = last * fraction;
                upper[i] = first * fraction;
            }
            correction = 2 * nearest < width ? upper[nearest] : lower[--nearest];
            result += correction;
        }
        if (!double.IsFinite(result) || !double.IsFinite(correction))
            return false;

        value = result;
        lastCorrection = correction;
        return true;
    }
}
