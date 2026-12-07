// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts spline_seam_at in solidcore/src/surface/spline_seam.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Moves the seam of a closed, tangent-continuous surface to an interior isoline.</summary>
    /// <param name="axis">The parameter axis that runs around the closed surface.</param>
    /// <param name="start">The new start strictly inside the active domain of <paramref name="axis"/>.</param>
    /// <param name="tolerance">The finite nonnegative model-space tolerance for the original seam rows and their weighted tangent legs.</param>
    /// <param name="surface">The surface over the original tail followed by the original head shifted by one period.</param>
    /// <returns>True if the clamped, closed axis has matching tangent directions and the new seam can be represented.</returns>
    /// <remarks>
    /// The other axis keeps its original parameterization. The old end row supplies the common row at the old seam.
    /// Its weights must agree with the old start row to a relative tolerance of 1e-12.
    /// </remarks>
    public bool TryMoveSmoothSeam(SurfaceParameterAxis axis, double start, double tolerance,
        [NotNullWhen(true)] out BSplineSurface? surface)
    {
        surface = null;
        if (!double.IsFinite(tolerance) || tolerance < 0)
            return false;
        if (axis == SurfaceParameterAxis.U)
            surface = MoveSmoothUSeam(start, tolerance);
        else if (axis == SurfaceParameterAxis.V)
            surface = SwapUV().MoveSmoothUSeam(start, tolerance)?.SwapUV();
        return surface is not null;
    }

    private BSplineSurface? MoveSmoothUSeam(double start, double tolerance)
    {
        var (first, last) = DomainU;
        if (!(first < start && start < last) || _knotsU[0] != first || _knotsU[^1] != last ||
            !HasSmoothClosedBoundary(_controlPoints, _weights, _countV, tolerance))
            return null;

        try
        {
            var (lower, upper) = SplitU(start);
            var rational = _weights.Length != 0;
            // Independently authored spans at a full-multiplicity knot can have two limits.
            if (!upper.ControlPoints[.._countV].SequenceEqual(lower.ControlPoints[^_countV..]) ||
                (rational && !upper.Weights[.._countV].SequenceEqual(lower.Weights[^_countV..])))
                return null;

            var knots = JoinShiftedSeamKnots(lower.KnotsU, upper.KnotsU, DegreeU);
            var points = JoinSeamRows(upper.ControlPoints, lower.ControlPoints, _countV);
            var weights = rational ? JoinSeamRows(upper.Weights, lower.Weights, _countV) : [];
            return CreateUnclamped(DegreeU, DegreeV, points, knots, _knotsV, weights);
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or InvalidOperationException)
        {
            return null;
        }
    }

    internal static bool HasSmoothClosedBoundary(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights, int columns,
        double tolerance)
    {
        const double relativeWeightTolerance = 1e-12;
        var lastRow = points.Length - columns;
        if (points.Length / columns < 3)
            return false;

        var legs = new (Vector3d Start, Vector3d End)[columns];
        var longest = (Length: 0d, Column: 0);
        for (var column = 0; column < columns; column++)
        {
            var last = lastRow + column;
            if (!(points[column].OffsetFrom(points[last]).Length <= tolerance))
                return false;

            var startScale = 1d;
            var endScale = 1d;
            if (!weights.IsEmpty)
            {
                if (Math.Abs(weights[column] - weights[last]) > weights[column] * relativeWeightTolerance)
                    return false;
                startScale = weights[column + columns] / weights[column];
                endScale = weights[last - columns] / weights[last];
            }

            var start = points[column + columns].OffsetFrom(points[column]).Scale(startScale);
            var end = points[last].OffsetFrom(points[last - columns]).Scale(endScale);
            if (!start.IsFinite || !end.IsFinite)
                return false;
            legs[column] = (start, end);
            var length = end.Length;
            if (length > longest.Length)
                longest = (length, column);
        }

        if (!(longest.Length > tolerance) || !double.IsFinite(longest.Length))
            return false;
        var (startLeg, endLeg) = legs[longest.Column];
        // One positive factor must work for every column, so blending the two rows
        // along the other parameter preserves the tangent direction at the old seam.
        var factor = startLeg.Divide(longest.Length).Dot(endLeg.Divide(longest.Length));
        if (!(factor > 0) || !double.IsFinite(factor))
            return false;
        foreach (var (start, end) in legs)
            if (!(start.Subtract(end.Scale(factor)).Length <= tolerance))
                return false;
        return true;
    }

    internal static double[] JoinShiftedSeamKnots(ReadOnlySpan<double> lower, ReadOnlySpan<double> upper, int degree)
    {
        var shifted = new double[lower.Length];
        for (var i = 0; i < lower.Length; i++)
            shifted[i] = upper[^1] + (lower[i] - lower[0]);
        SplineKnots.ValidateMappedKnots(lower, shifted);

        var tail = upper[..^1];
        var head = shifted.AsSpan(degree + 1);
        var joined = new double[tail.Length + head.Length];
        tail.CopyTo(joined);
        head.CopyTo(joined.AsSpan(tail.Length));
        return joined;
    }

    internal static T[] JoinSeamRows<T>(ReadOnlySpan<T> upper, ReadOnlySpan<T> lower, int columns)
    {
        var joined = new T[upper.Length + lower.Length - columns];
        upper.CopyTo(joined);
        lower[columns..].CopyTo(joined.AsSpan(upper.Length));
        return joined;
    }
}
