// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts interpolation, continuity and compatibility in SolidCore's primitive/api_curve_ops.rs. See NOTICE.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

public static partial class CurveOperations
{
    /// <summary>Interpolates points with a cubic spline using the selected parameter spacing.</summary>
    /// <param name="points">At least four finite points in traversal order.</param>
    /// <param name="parameterization">The uniform, chord-length, or centripetal spacing.</param>
    /// <returns>The portable clamped cubic on [0, 1].</returns>
    /// <exception cref="ArgumentException">The point set or spacing is invalid. Distance-based spacing requires separated consecutive points.</exception>
    /// <exception cref="ArithmeticException">The interpolation cannot be represented.</exception>
    public static SplineCurveRecord InterpolateCubic(ReadOnlySpan<Coordinate3> points,
        SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength) =>
        (SplineCurveRecord)CurveConverter.ToRecord(BSplineCurve.Interpolate(ReadFitSamples(points, 4), 3, parameterization));

    /// <summary>Returns compatible copies of the input spline records in their original order.</summary>
    /// <param name="curves">At least two polynomial or positive-weight rational spline records.</param>
    /// <param name="knotTolerance">The nonnegative parameter tolerance for snapping nearby knots.</param>
    /// <returns>Curves sharing a degree, clamped knot vector, and weight representation. Different domains are mapped to [0, 1].</returns>
    /// <exception cref="ArgumentException">A record, tolerance, or input count is invalid.</exception>
    /// <exception cref="ArithmeticException">The common basis or a control cannot be represented.</exception>
    public static SplineCurveRecord[] MakeSplineCurvesCompatible(ReadOnlySpan<SplineCurveRecord> curves, double knotTolerance = 1e-8)
    {
        if (curves.Length < 2)
            throw new ArgumentException("Provide at least two spline curves.", nameof(curves));
        var sources = new BSplineCurve[curves.Length];
        for (var i = 0; i < sources.Length; i++)
            sources[i] = (BSplineCurve)CurveConverter.ToKernel(curves[i]);
        var compatible = BSplineCurve.MakeCompatible(sources, knotTolerance);
        var result = new SplineCurveRecord[compatible.Length];
        for (var i = 0; i < result.Length; i++)
            result[i] = (SplineCurveRecord)CurveConverter.ToRecord(compatible[i]);
        return result;
    }

    /// <summary>Classifies the one-sided continuity of a portable curve at a parameter.</summary>
    /// <param name="curve">The curve definition to evaluate.</param>
    /// <param name="parameter">A finite parameter in its natural domain.</param>
    /// <returns>The parametric and geometric continuity orders under the standard half-degree angle tolerance.</returns>
    /// <exception cref="ArgumentException">The curve or parameter is invalid.</exception>
    /// <exception cref="ArithmeticException">The continuity cannot be evaluated.</exception>
    public static CurveContinuity EvaluateContinuity(CurveRecord curve, double parameter) =>
        CurveContinuity.Evaluate(CurveConverter.ToKernel(curve), parameter);
}
