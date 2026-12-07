// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/rational_rim.rs.

namespace TedToolkit.Geometry.Ops;

/// <summary>Certifies the continuous paired distance between an exact spline and a fitted rim, or between two fitted rims.</summary>
public static class RationalRimOperations
{
    /// <inheritdoc cref="RationalRimQueries.GetGapBound"/>
    public static double? GetGapBound(ReadOnlySpan<RationalRimPiece> first, ReadOnlySpan<RationalRimPiece> second,
        double tolerance, ref int remainingWork, bool reverseFirst = false, bool reverseSecond = false) =>
        RationalRimQueries.GetGapBound(first, second, tolerance, ref remainingWork, reverseFirst, reverseSecond);

    /// <inheritdoc cref="RationalRimQueries.GetGapBoundToSpline"/>
    public static double? GetGapBoundToSpline(ReadOnlySpan<RationalRimPiece> fitted, HomogeneousBSplineCurve spline,
        double tolerance, ref int remainingWork, bool reverseFitted = false, bool reverseSpline = false) =>
        RationalRimQueries.GetGapBoundToSpline(fitted, spline, tolerance, ref remainingWork, reverseFitted, reverseSpline);
}
