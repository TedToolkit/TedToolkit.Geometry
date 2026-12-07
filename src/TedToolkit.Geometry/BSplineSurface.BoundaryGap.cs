// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the boundary certificate in solidcore/src/nurbs/b_spline_surface/closure.rs. See NOTICE.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Bounds the distance between paired points on the two end boundaries of a spline axis.</summary>
    /// <param name="axis">The axis whose lower and upper boundaries are compared at the same transverse parameter.</param>
    /// <param name="upperBound">The certified maximum gap in model units on success.</param>
    /// <returns>True when the clamped spline net admits a finite gap certificate.</returns>
    /// <remarks>Both axes must be clamped. For a rational surface the bound includes the variation of the paired weights.</remarks>
    public bool TryGetBoundaryGapBound(SurfaceParameterAxis axis, out double upperBound) =>
        TryGetBoundaryGapBound(axis, out upperBound, out _);

    /// <summary>Checks whether both boundary rows can be joined within a model-space tolerance with their weights intact.</summary>
    /// <param name="axis">The axis supplying the two boundary rows.</param>
    /// <param name="tolerance">The finite nonnegative maximum gap.</param>
    /// <returns>True if the gap is certified within tolerance and corresponding boundary weights are equal.</returns>
    public bool ClosesWithin(SurfaceParameterAxis axis, double tolerance) =>
        double.IsFinite(tolerance) && tolerance >= 0 && TryGetBoundaryGapBound(axis, out var upper, out var weightsMatch) &&
        weightsMatch && upper <= tolerance;

    private bool TryGetBoundaryGapBound(SurfaceParameterAxis axis, out double upperBound, out bool weightsMatch)
    {
        upperBound = 0;
        weightsMatch = true;
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V) ||
            !IsGapBoundaryClamped(_knotsU, DegreeU) || !IsGapBoundaryClamped(_knotsV, DegreeV))
            return false;
        foreach (var weight in _weights)
            if (!double.IsNormal(weight) || !double.IsNormal(1 / weight))
                return false;

        var (count, stride, opposite) = axis == SurfaceParameterAxis.U
            ? (_countV, 1, _controlPoints.Length - _countV)
            : (ControlPointCountU, _countV, _countV - 1);
        var pairedGap = 0d;
        var leastRatio = double.PositiveInfinity;
        var largestRatio = 0d;
        for (var i = 0; i < count; i++)
        {
            var first = i * stride;
            var last = first + opposite;
            pairedGap = Math.Max(pairedGap, BoundaryControlDistance(_controlPoints[first], _controlPoints[last]));
            if (_weights.Length == 0)
                continue;
            var a = _weights[first];
            var b = _weights[last];
            weightsMatch &= a == b;
            var ratio = a == b ? (RoundedInterval)1 : (RoundedInterval)b / a;
            if (!(ratio.Low > 0) || !double.IsNormal(ratio.Low) || !double.IsNormal(ratio.High))
                return false;
            leastRatio = Math.Min(leastRatio, ratio.Low);
            largestRatio = Math.Max(largestRatio, ratio.High);
        }

        if (!double.IsFinite(pairedGap))
            return false;
        if (weightsMatch)
        {
            upperBound = pairedGap;
            return true;
        }

        var reach = 0d;
        for (var i = 1; i < count; i++)
            reach = Math.Max(reach, BoundaryControlDistance(_controlPoints[0], _controlPoints[i * stride]));
        // The L1 change of the normalized basis weights is bounded by the spread
        // of the paired weight ratios. Multiplying by the net's reach bounds its positional effect.
        var spread = (RoundedInterval)largestRatio / leastRatio - 1;
        var total = (RoundedInterval)pairedGap + spread * reach;
        if (!double.IsFinite(total.High))
            return false;
        upperBound = total.High;
        return true;
    }

    private static bool IsGapBoundaryClamped(ReadOnlySpan<double> knots, int degree) =>
        knots[0] == knots[degree] && knots[degree + 1] > knots[0] &&
        knots[^(degree + 1)] == knots[^1] && knots[^(degree + 2)] < knots[^1];

    private static double BoundaryControlDistance(Point3d first, Point3d second) => first == second
        ? 0 : (new RoundedVector3d(first) - new RoundedVector3d(second)).ScaledLength().High;
}
