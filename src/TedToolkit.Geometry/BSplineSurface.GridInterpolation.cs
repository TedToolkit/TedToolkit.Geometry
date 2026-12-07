// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the tensor-product fitting in SolidCore's nurbs/srf_fit.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Computes common U and V sample parameters from a rectangular grid.</summary>
    /// <param name="points">Finite points with V varying fastest.</param>
    /// <param name="countU">The number of points in U.</param>
    /// <param name="countV">The number of points in V.</param>
    /// <param name="parameterization">Uniform, chord-length, or centripetal spacing.</param>
    /// <returns>One normalized parameter per site in each direction.</returns>
    /// <remarks>Distance-based spacing averages only noncollapsed grid lines. Repeated samples can produce repeated parameters.</remarks>
    /// <exception cref="ArgumentException">The grid or parameterization is invalid.</exception>
    /// <exception cref="ArithmeticException">One direction has no noncollapsed grid line for distance-based spacing.</exception>
    public static (double[] U, double[] V) GetGridInterpolationParameters(ReadOnlySpan<Point3d> points,
        int countU, int countV, SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength)
    {
        ValidateGridSamples(points, countU, countV, minimumCount: 1);
        return GetGridParameters(points, countU, countV, parameterization, requireDistinct: false);
    }

    /// <summary>Computes the sample parameters along one direction of a rectangular grid.</summary>
    /// <param name="points">Finite points with V varying fastest.</param>
    /// <param name="countU">The number of points in U.</param>
    /// <param name="countV">The number of points in V.</param>
    /// <param name="axis">The direction to parameterize.</param>
    /// <param name="parameterization">Uniform, chord-length, or centripetal spacing.</param>
    /// <returns>Normalized sites. A collapsed direction has zero interior sites, and a single site is returned as one.</returns>
    /// <exception cref="ArgumentException">The grid, axis, or parameterization is invalid.</exception>
    public static double[] GetGridInterpolationParameters(ReadOnlySpan<Point3d> points,
        int countU, int countV, SurfaceParameterAxis axis,
        SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength)
    {
        ValidateGridSamples(points, countU, countV, minimumCount: 1);
        return GetGridParametersOnAxis(points, countU, countV, axis, parameterization, static (a, b) => PositionOffset(a, b).Length);
    }

    internal static (double[] U, double[] V) GetHomogeneousGridParameters(ReadOnlySpan<HomogeneousPoint3d> samples,
        int countU, int countV, SplineInterpolationParameterization parameterization)
    {
        ValidateHomogeneousGrid(samples, countU, countV);
        return GetGridParameters(samples, countU, countV, parameterization, HomogeneousChord, requireDistinct: false);
    }

    internal static double[] GetHomogeneousGridParameters(ReadOnlySpan<HomogeneousPoint3d> samples,
        int countU, int countV, SurfaceParameterAxis axis, SplineInterpolationParameterization parameterization)
    {
        ValidateHomogeneousGrid(samples, countU, countV);
        return GetGridParametersOnAxis(samples, countU, countV, axis, parameterization, HomogeneousChord);
    }

    private static double[] GetGridParametersOnAxis<T>(ReadOnlySpan<T> points, int countU, int countV,
        SurfaceParameterAxis axis, SplineInterpolationParameterization parameterization, Func<T, T, ScaledNumber> measure)
    {
        ValidateGridParameterization(parameterization);
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V))
            throw new ArgumentOutOfRangeException(nameof(axis));
        var alongU = axis == SurfaceParameterAxis.U;
        var sites = new double[alongU ? countU : countV];
        _ = FillGridParameters(points, sites, alongU ? countV : countU,
            alongU ? countV : 1, alongU ? 1 : countV, parameterization, measure);
        return sites;
    }

    private static ScaledNumber HomogeneousChord(HomogeneousPoint3d a, HomogeneousPoint3d b)
    {
        // SolidCore's homogeneous fit uses all four unprojected coordinates, including weight.
        var spatial = ScaledVector3d.From(a.Numerator).Subtract(ScaledVector3d.From(b.Numerator));
        var weight = ScaledNumber.From(a.Weight).Subtract(ScaledNumber.From(b.Weight));
        return spatial.Dot(spatial).Add(weight.Multiply(weight)).SquareRoot();
    }

    /// <summary>Interpolates a rectangular grid on specified clamped knot vectors.</summary>
    /// <param name="points">Finite points with V varying fastest.</param>
    /// <param name="parametersU">Finite strictly increasing U sample sites.</param>
    /// <param name="parametersV">Finite strictly increasing V sample sites.</param>
    /// <param name="degreeU">The positive U degree, less than the number of U sites.</param>
    /// <param name="degreeV">The positive V degree, less than the number of V sites.</param>
    /// <param name="knotsU">Expanded U knots with one control per U site and the same endpoints as the U sites.</param>
    /// <param name="knotsV">Expanded V knots with one control per V site and the same endpoints as the V sites.</param>
    /// <returns>A surface that interpolates the samples at the supplied sites.</returns>
    /// <exception cref="ArgumentException">The points, sites, degrees, or knots are invalid.</exception>
    /// <exception cref="ArithmeticException">The collocation system cannot be solved at double precision.</exception>
    public static BSplineSurface InterpolateGrid(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> parametersU,
        ReadOnlySpan<double> parametersV, int degreeU, int degreeV, ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV)
    {
        var countU = parametersU.Length;
        var countV = parametersV.Length;
        ValidateSampleGrid(points, countU, countV, countU, countV, degreeU, degreeV);
        return FitGrid(points, parametersU, parametersV, countU, countV, degreeU, degreeV, leastSquares: false,
            ReadGridInterpolationKnots(parametersU, degreeU, knotsU, nameof(knotsU)),
            ReadGridInterpolationKnots(parametersV, degreeV, knotsV, nameof(knotsV)));
    }

    internal static BSplineSurfaceFunction InterpolateScalarGrid(ReadOnlySpan<double> samples, ReadOnlySpan<double> parametersU,
        ReadOnlySpan<double> parametersV, int degreeU, int degreeV)
    {
        var countU = parametersU.Length;
        var countV = parametersV.Length;
        SplineBasis.ValidateFunctionCoefficients(samples, (long)countU * countV);
        ValidateTensorInterpolationAxis(parametersU, degreeU, nameof(parametersU), nameof(degreeU));
        ValidateTensorInterpolationAxis(parametersV, degreeV, nameof(parametersV), nameof(degreeV));
        var fitU = new GridAxisFit(parametersU, countU, degreeU, leastSquares: false);
        var fitV = new GridAxisFit(parametersV, countV, degreeV, leastSquares: false);
        var controls = FitTensorGrid(samples, countU, countV, countU, countV, fitU, fitV,
            static (axis, values, fitted) => axis.SolveScalars(values, fitted));
        return new(degreeU, degreeV, controls, fitU.Knots, fitV.Knots);
    }

    internal static HomogeneousBSplineSurface InterpolateHomogeneousGrid(ReadOnlySpan<HomogeneousPoint3d> samples,
        ReadOnlySpan<double> parametersU, ReadOnlySpan<double> parametersV, int degreeU, int degreeV,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV)
    {
        var countU = parametersU.Length;
        var countV = parametersV.Length;
        ValidateHomogeneousGrid(samples, countU, countV);
        ValidateTensorInterpolationAxis(parametersU, degreeU, nameof(parametersU), nameof(degreeU));
        ValidateTensorInterpolationAxis(parametersV, degreeV, nameof(parametersV), nameof(degreeV));
        var fitU = new GridAxisFit(parametersU, countU, degreeU, leastSquares: false,
            knotsU.IsEmpty ? null : ReadGridInterpolationKnots(parametersU, degreeU, knotsU, nameof(knotsU)), homogeneous: true);
        var fitV = new GridAxisFit(parametersV, countV, degreeV, leastSquares: false,
            knotsV.IsEmpty ? null : ReadGridInterpolationKnots(parametersV, degreeV, knotsV, nameof(knotsV)), homogeneous: true);
        var controls = FitTensorGrid(samples, countU, countV, countU, countV, fitU, fitV,
            static (axis, values, fitted) => axis.SolveHomogeneous(values, fitted));
        return new(degreeU, degreeV, controls, fitU.Knots, fitV.Knots);
    }

    private static void ValidateHomogeneousGrid(ReadOnlySpan<HomogeneousPoint3d> samples, int countU, int countV)
    {
        if (countU < 1 || countV < 1 || (long)countU * countV != samples.Length)
            throw new ArgumentException("The homogeneous samples must match a nonempty rectangular grid.", nameof(samples));
        foreach (var sample in samples)
            if (!sample.Numerator.IsFinite || !double.IsFinite(sample.Weight))
                throw new ArgumentException("The homogeneous samples must be finite.", nameof(samples));
    }

    private static void ValidateTensorInterpolationAxis(ReadOnlySpan<double> sites, int degree, string sitesName, string degreeName)
    {
        if (degree < 1 || degree >= sites.Length)
            throw new ArgumentOutOfRangeException(degreeName);
        ValidateGridParameters(sites, sitesName);
    }

    private static double[] ReadGridInterpolationKnots(ReadOnlySpan<double> sites, int degree,
        ReadOnlySpan<double> knots, string name)
    {
        ValidateGridParameters(sites, name);
        if (knots.Length != (long)sites.Length + degree + 1 || knots[0] != sites[0] || knots[^1] != sites[^1])
            throw new ArgumentException("The expanded knot vector must match the site count and interval.", name);
        SplineBasis.ValidateKnots(knots, degree, sites.Length, name);
        return knots.ToArray();
    }
}
