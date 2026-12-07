// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts N_CrvSplit in NL_CrvTool.cpp, USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Splits the curve into two pieces whose domains meet at an interior parameter.</summary>
    /// <param name="parameter">A finite parameter strictly inside the active domain.</param>
    /// <param name="snapTolerance">
    /// A finite, nonnegative distance in parameter units. If positive, the first active knot strictly within
    /// this distance replaces the supplied parameter. Zero uses the exact parameter.
    /// </param>
    /// <returns>The lower- and higher-parameter pieces. Each has a clamped endpoint at the split.</returns>
    /// <exception cref="ArgumentOutOfRangeException">
    /// The snap tolerance is invalid, or the supplied or snapped parameter is outside the open active domain.
    /// </exception>
    public (BSplineCurve Left, BSplineCurve Right) Split(double parameter, double snapTolerance = 0)
    {
        var (split, insertions, leftCount, rightStart, leftKnots, rightKnots) =
            SplineKnots.PrepareCurveSplit(_knots, Degree, parameter, snapTolerance);
        var refined = InsertKnot(split, insertions);
        var points = refined.ControlPoints;
        var weights = refined.Weights;
        return (
            FromControlNet(Degree, points[..leftCount], leftKnots, weights.IsEmpty ? default : weights[..leftCount]),
            FromControlNet(Degree, points[rightStart..], rightKnots, weights.IsEmpty ? default : weights[rightStart..]));
    }
}
