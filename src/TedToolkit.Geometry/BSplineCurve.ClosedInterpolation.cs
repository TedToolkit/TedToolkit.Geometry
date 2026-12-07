// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_FitCrvApproxClosedConditions in NL_CrvFit.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Interpolates points around a closed curve and estimates the shared seam derivatives.</summary>
    /// <param name="points">At least two finite samples in traversal order. The first sample may be repeated at the end.</param>
    /// <param name="degree">The positive spline degree, below the number of interpolation constraints.</param>
    /// <param name="continuityOrder">The highest matched derivative order at the seam, from zero through degree minus one.</param>
    /// <param name="parameterization">The rule for generating sample parameters in [0, 1].</param>
    /// <remarks>
    /// The seam derivatives come from a local interpolant through neighboring points on both sides.
    /// The resulting curve is clamped and evaluates the two sides at parameters zero and one.
    /// </remarks>
    /// <exception cref="ArgumentException">The samples or count of constraints are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree, continuity order, or parameterization is invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolation or its seam derivatives exceed the available precision.</exception>
    public static BSplineCurve InterpolateClosed(ReadOnlySpan<Point3d> points, int degree = 3, int continuityOrder = 1,
        SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength) =>
        InterpolateClosedCore(points, [], degree, continuityOrder, parameterization);

    /// <summary>Interpolates points around a closed curve with identical supplied derivatives at both sides of the seam.</summary>
    /// <param name="points">At least two finite samples in traversal order. The first sample may be repeated at the end.</param>
    /// <param name="seamDerivatives">Derivatives in [0, 1] parameter units, ordered from first through degree minus one.</param>
    /// <param name="degree">The positive spline degree, below the number of interpolation constraints.</param>
    /// <param name="parameterization">The rule for generating sample parameters in [0, 1].</param>
    /// <returns>A closed clamped polynomial spline matching both endpoints and the specified seam derivatives.</returns>
    /// <exception cref="ArgumentException">The samples or derivatives are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree, derivative order, or parameterization is invalid.</exception>
    /// <exception cref="ArithmeticException">The interpolating control net exceeds the available precision.</exception>
    public static BSplineCurve InterpolateClosed(ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> seamDerivatives,
        int degree = 3, SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength) =>
        InterpolateClosedCore(points, seamDerivatives, degree, seamDerivatives.Length, parameterization);

    private static BSplineCurve InterpolateClosedCore(ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> seamDerivatives,
        int degree, int continuityOrder, SplineInterpolationParameterization parameterization)
    {
        if (points.Length < 2)
            throw new ArgumentException("Closed interpolation requires at least two samples.", nameof(points));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(degree);
        ArgumentOutOfRangeException.ThrowIfNegative(continuityOrder);
        ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(continuityOrder, degree);

        var appendStart = points[0] != points[^1];
        var pointCount = (long)points.Length + (appendStart ? 1 : 0);
        var constraintCount = pointCount + 2L * continuityOrder;
        if (degree >= constraintCount)
            throw new ArgumentOutOfRangeException(nameof(degree), "The degree must be below the total number of constraints.");
        if (constraintCount + degree + 1 > Array.MaxLength)
            throw new ArgumentException("The resulting knot vector would exceed the supported array size.", nameof(points));
        if (appendStart)
        {
            var closed = new Point3d[(int)pointCount];
            points.CopyTo(closed);
            closed[^1] = points[0];
            points = closed;
        }

        if (seamDerivatives.IsEmpty && continuityOrder > 0)
        {
            var estimated = new Vector3d[continuityOrder];
            ValidateInterpolation(points, degree, estimated, estimated);
            var parameters = GetInterpolationParameters(points, parameterization, minimumChordLength: 0);
            EstimateSeamDerivatives(points, parameters, degree, estimated);
            return InterpolateCore(points, parameters, degree, estimated, estimated);
        }

        ValidateInterpolation(points, degree, seamDerivatives, seamDerivatives);
        var sites = GetInterpolationParameters(points, parameterization, minimumChordLength: 0);
        return InterpolateCore(points, sites, degree, seamDerivatives, seamDerivatives);
    }

    private static void EstimateSeamDerivatives(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> parameters,
        int degree, Span<Vector3d> derivatives)
    {
        var last = points.Length - 1;
        var before = Math.Min(last - last / 2, degree + 1);
        var after = Math.Min(last / 2, degree + 1);
        var first = last - before;
        var local = new Point3d[before + after + 1];
        var sites = new double[local.Length];
        points[first..].CopyTo(local);
        points.Slice(1, after).CopyTo(local.AsSpan(before + 1));

        // Unwrap the seam while keeping the increments in the final curve's units.
        for (var i = 1; i <= before; i++)
            sites[i] = sites[i - 1] + (parameters[first + i] - parameters[first + i - 1]);
        for (var i = 1; i <= after; i++)
            sites[before + i] = sites[before + i - 1] + (parameters[i] - parameters[i - 1]);

        var localDegree = Math.Min(degree, local.Length - 1);
        ValidateInterpolationParameters(sites, local.Length);
        var seam = InterpolateCore(local, sites, localDegree, [], []);
        seam.EvaluateDerivatives(sites[before], derivatives);
    }
}
