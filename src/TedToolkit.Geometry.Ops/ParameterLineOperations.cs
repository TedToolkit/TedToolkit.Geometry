// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/parameter_line.rs.

namespace TedToolkit.Geometry.Ops;

/// <summary>Extracts exact spline representations of UV line segments and restricted spline rows.</summary>
public static class ParameterLineOperations
{
    /// <inheritdoc cref="HomogeneousBSplineSurface.ExtractParameterLine(Point2d, Point2d, ref int)"/>
    public static HomogeneousBSplineCurve Extract(HomogeneousBSplineSurface surface, Point2d start, Point2d end, ref int remainingWork)
    {
        ArgumentNullException.ThrowIfNull(surface);
        return surface.ExtractParameterLine(start, end, ref remainingWork);
    }

    /// <inheritdoc cref="SplineParameterLine.RestrictRow"/>
    public static HomogeneousBSplineCurve RestrictRow(HomogeneousBSplineCurve row, ParameterInterval interval) =>
        SplineParameterLine.RestrictRow(row, interval);

    /// <inheritdoc cref="SplineParameterLine.GetBezierBasis"/>
    public static double[] GetBezierBasis(ReadOnlySpan<double> knots, double start, double end) =>
        SplineParameterLine.GetBezierBasis(knots, start, end);

    /// <inheritdoc cref="SplineParameterLine.SplitBasis"/>
    public static (double Left, double Right)? SplitBasis(ReadOnlySpan<double> knots, double knot) =>
        SplineParameterLine.SplitBasis(knots, knot);
}
