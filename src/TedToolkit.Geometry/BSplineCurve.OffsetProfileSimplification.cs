// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the polynomial simple-knot path of N_CrvRemoveKnotsDerivConstraints in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    private BSplineCurve SimplifySampledPolynomial(double tolerance, bool protectEndpointDerivatives, CancellationToken cancellationToken)
    {
        var errors = new double[ControlPoints.Length - Degree];
        var rejected = new HashSet<double>();
        var curve = this;
        var degree = Degree;
        var maxima = new double[degree + 2];
        while (curve.ControlPoints.Length > degree + 1)
        {
            BSplineCurve? selected = null;
            var error = double.PositiveInfinity;
            var knot = -1;
            for (var i = degree + 1; i < curve.ControlPoints.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (protectEndpointDerivatives && (i == degree + 1 || i == curve.ControlPoints.Length - 1))
                    continue;
                var parameter = curve.Knots[i];
                if (rejected.Contains(parameter))
                    continue;
                var (candidate, removed) = curve.RemoveKnotCore(parameter, double.MaxValue, 1, batch: true, out var residual);
                if (removed != 1 || !(residual < error))
                    continue;
                selected = candidate;
                error = residual;
                knot = i;
            }
            if (selected is null)
                break;
            var start = knot - (degree + 2) / 2;
            var count = (degree & 1) == 1 ? degree + 1 : degree + 2;
            FillRemovalInfluence(curve.Knots, degree, knot, start, maxima.AsSpan(0, count));
            var allowed = true;
            for (var i = 0; i < count; i++)
            {
                var span = start + i - degree;
                if ((uint)span < (uint)errors.Length && errors[span] + maxima[i] * error > tolerance)
                {
                    allowed = false;
                    break;
                }
            }
            if (!allowed)
            {
                rejected.Add(curve.Knots[knot]);
                continue;
            }
            for (var i = 0; i < count; i++)
            {
                var span = start + i - degree;
                if ((uint)span < (uint)errors.Length)
                    errors[span] += maxima[i] * error;
            }
            var index = knot - degree;
            errors[index - 1] = Math.Max(errors[index - 1], errors[index]);
            errors.AsSpan(index + 1).CopyTo(errors.AsSpan(index));
            Array.Resize(ref errors, errors.Length - 1);
            curve = selected;
        }
        return curve;
    }

    private static void FillRemovalInfluence(ReadOnlySpan<double> knots, int degree, int knot, int start, Span<double> coefficients)
    {
        var size = degree + 1;
        Span<double> minLeft = size <= 64 ? stackalloc double[size] : new double[size];
        if ((degree & 1) == 1)
        {
            SplineBasis.ReadSpanExtrema(knots, degree, start, minLeft, coefficients);
            return;
        }
        Span<double> maxLeft = size <= 64 ? stackalloc double[size] : new double[size];
        Span<double> minRight = size <= 64 ? stackalloc double[size] : new double[size];
        Span<double> maxRight = size <= 64 ? stackalloc double[size] : new double[size];
        SplineBasis.ReadSpanExtrema(knots, degree, start, minLeft, maxLeft);
        SplineBasis.ReadSpanExtrema(knots, degree, start + 1, minRight, maxRight);
        var t = knots[knot];
        var alpha = (t - knots[start]) / (knots[start + degree + 1] - knots[start]);
        var beta = (t - knots[start + 1]) / (knots[start + degree + 2] - knots[start + 1]);
        var blend = alpha / (alpha + beta);
        var left = blend * alpha;
        var right = (1 - blend) * (1 - beta);
        coefficients[0] = left * maxLeft[0];
        coefficients[^1] = right * maxRight[^1];
        for (var i = 1; i <= degree; i++)
            coefficients[i] = Math.Max(Math.Abs(left * maxLeft[i] - right * minRight[i - 1]),
                Math.Abs(right * maxRight[i - 1] - left * minLeft[i]));
    }
}
