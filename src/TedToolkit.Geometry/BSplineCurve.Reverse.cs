// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvReverse and NI_ReverseKnots in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Returns a curve with the control points, weights, and knots in reversed parameter order.</summary>
    /// <remarks>
    /// For a knot vector with outer endpoints a and b, source parameter u maps to a + b - u.
    /// For unclamped curves the active domain is reflected by the same mapping.
    /// </remarks>
    /// <exception cref="ArithmeticException">Two distinct knots would coincide after rounding.</exception>
    public BSplineCurve Reverse()
    {
        var knots = SplineKnots.ReverseKnots(_knots);
        var points = (Point3d[])_controlPoints.Clone();
        var weights = (double[])_weights.Clone();
        Array.Reverse(points);
        Array.Reverse(weights);
        return FromControlNet(Degree, points, knots, weights);
    }

    /// <summary>Reverses the curve and maps an interval by the same parameter reflection.</summary>
    /// <param name="interval">An interval with finite, ordered endpoints.</param>
    /// <returns>The reversed curve and the reflected interval, in increasing parameter order.</returns>
    /// <exception cref="ArgumentException">The interval endpoints are invalid.</exception>
    /// <exception cref="ArithmeticException">The reversal cannot preserve distinct knots or finite interval endpoints.</exception>
    public (BSplineCurve Curve, ParameterInterval Interval) Reverse(ParameterInterval interval)
    {
        var mapped = SplineKnots.ReverseCurveInterval(_knots, interval);
        return (Reverse(), mapped);
    }
}
