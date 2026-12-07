// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the unconstrained branch of N_FitSrfLstSqBoundary, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Fits a polynomial B-spline surface to scattered spatial samples.</summary>
    /// <param name="points">Finite spatial samples. At least three must define a projection plane.</param>
    /// <param name="controlCountU">The number of control points along U.</param>
    /// <param name="controlCountV">The number of control points along V.</param>
    /// <param name="degreeU">The positive polynomial degree along U.</param>
    /// <param name="degreeV">The positive polynomial degree along V.</param>
    /// <returns>A clamped polynomial surface fitted by least squares.</returns>
    /// <remarks>UV coordinates come from the fitted projection plane. The requested control counts are fixed.</remarks>
    /// <exception cref="ArgumentException">The samples or requested control grid are invalid.</exception>
    /// <exception cref="ArithmeticException">Parameterization or fitting failed.</exception>
    public static BSplineSurface ApproximateScatteredPoints(ReadOnlySpan<Point3d> points,
        int controlCountU, int controlCountV, int degreeU, int degreeV) =>
        ApproximateScatteredPoints(points, ParameterizeScatteredPoints(points), controlCountU, controlCountV,
            degreeU, degreeV);

    /// <summary>Fits a polynomial B-spline surface to samples with known UV coordinates.</summary>
    /// <param name="points">Finite spatial samples.</param>
    /// <param name="parameters">One finite UV coordinate per sample.</param>
    /// <param name="controlCountU">The number of control points along U.</param>
    /// <param name="controlCountV">The number of control points along V.</param>
    /// <param name="degreeU">The positive polynomial degree along U.</param>
    /// <param name="degreeV">The positive polynomial degree along V.</param>
    /// <param name="sampleWeights">Empty for equal weighting, or one finite weight per sample.</param>
    /// <param name="knotsU">An optional expanded clamped U knot vector.</param>
    /// <param name="knotsV">An optional expanded clamped V knot vector.</param>
    /// <returns>A clamped polynomial surface fitted by least squares.</returns>
    /// <remarks>
    /// An equation is omitted when its sample weight is nonpositive or its UV lies outside the fitting
    /// domain. Nonzero weights contribute to inferred bounds. Knot placement also considers parameters
    /// with zero or negative weights within those bounds. When there are at most as many equations as
    /// control points, the fit adds stretching and bending penalties and supports up to 1,000 control points.
    /// </remarks>
    /// <exception cref="ArgumentException">Samples, parameters, weights, knots, or the control grid are invalid.</exception>
    /// <exception cref="ArithmeticException">There are no usable samples, an inferred domain is degenerate,
    /// or the solver cannot compute a finite result.</exception>
    public static BSplineSurface ApproximateScatteredPoints(ReadOnlySpan<Point3d> points,
        ReadOnlySpan<Point2d> parameters, int controlCountU, int controlCountV, int degreeU, int degreeV,
        ReadOnlySpan<double> sampleWeights = default, ReadOnlySpan<double> knotsU = default,
        ReadOnlySpan<double> knotsV = default)
    {
        ValidateScatteredSamples(points, 1);
        if (parameters.Length != points.Length)
            throw new ArgumentException("Supply one UV coordinate per sample.", nameof(parameters));
        if (!sampleWeights.IsEmpty && sampleWeights.Length != points.Length)
            throw new ArgumentException("Supply one weight per sample.", nameof(sampleWeights));
        ValidateScatteredGrid(controlCountU, degreeU, knotsU, nameof(controlCountU), nameof(knotsU));
        ValidateScatteredGrid(controlCountV, degreeV, knotsV, nameof(controlCountV), nameof(knotsV));
        if ((long)controlCountU * controlCountV > Array.MaxLength)
            throw new ArgumentException("The control grid is too large.");

        var retained = new int[points.Length];
        var rowCount = 0;
        for (var index = 0; index < points.Length; index++)
        {
            var uv = parameters[index];
            var weight = sampleWeights.IsEmpty ? 1 : sampleWeights[index];
            if (!double.IsFinite(uv.X) || !double.IsFinite(uv.Y))
                throw new ArgumentException("The UV coordinates must be finite.", nameof(parameters));
            if (!double.IsFinite(weight))
                throw new ArgumentException("Sample weights must be finite.", nameof(sampleWeights));
            if (weight > 0 && InScatteredDomain(uv.X, knotsU, degreeU, controlCountU) &&
                InScatteredDomain(uv.Y, knotsV, degreeV, controlCountV))
                retained[rowCount++] = index;
        }
        if (rowCount == 0)
            throw new ArithmeticException("No positive-weight sample lies in the fitting domain.");

        var controlCount = controlCountU * controlCountV;
        var regularized = rowCount <= controlCount;
        if (regularized && controlCount > LuFactorization.MaximumOrder)
            throw new ArgumentException("The regularized control grid exceeds the supported LU order.");
        (var selectedU, var selectedV) = SelectScatteredKnots(parameters, sampleWeights,
            controlCountU, controlCountV, degreeU, degreeV, knotsU, knotsV);

        var coefficients = new DenseMatrix(rowCount, controlCount);
        var rhs = new[] { new double[rowCount], new double[rowCount], new double[rowCount] };
        var basisU = new double[degreeU + 1];
        var basisV = new double[degreeV + 1];
        for (var row = 0; row < rowCount; row++)
        {
            var index = retained[row];
            var uv = parameters[index];
            var point = points[index];
            var weight = sampleWeights.IsEmpty ? 1 : Math.Sqrt(sampleWeights[index]);
            var firstU = SplineBasis.Evaluate(selectedU, uv.X, basisU, default, SplineKnotSide.Left);
            var firstV = SplineBasis.Evaluate(selectedV, uv.Y, basisV, default, SplineKnotSide.Left);
            for (var j = 0; j <= degreeV; j++)
                for (var i = 0; i <= degreeU; i++)
                    coefficients[row, (firstV + j) * controlCountU + firstU + i] = (basisU[i] * basisV[j]) * weight;
            rhs[0][row] = point.X * weight;
            rhs[1][row] = point.Y * weight;
            rhs[2][row] = point.Z * weight;
        }

        var solved = regularized
            ? SolveRegularizedScatteredFit(coefficients, rhs, selectedU, selectedV, degreeU, degreeV)
            : SolveScatteredFit(coefficients, rhs);
        var net = new Point3d[controlCount];
        for (var i = 0; i < controlCountU; i++)
            for (var j = 0; j < controlCountV; j++)
            {
                var index = j * controlCountU + i;
                var point = new Point3d(solved[0][index], solved[1][index], solved[2][index]);
                if (!point.IsFinite)
                    throw new ArithmeticException("The fitted control points are not finite.");
                net[i * controlCountV + j] = point;
            }
        return new(degreeU, degreeV, net, selectedU, selectedV);
    }

    private static bool InScatteredDomain(double coordinate, ReadOnlySpan<double> knots, int degree, int count) =>
        knots.IsEmpty || coordinate >= knots[degree] && coordinate <= knots[count];

    private static void ValidateScatteredGrid(int count, int degree, ReadOnlySpan<double> knots,
        string countName, string knotsName)
    {
        if (degree < 1 || count <= degree || (long)count + degree + 1 > Array.MaxLength)
            throw new ArgumentException("Each control point count must exceed its positive polynomial degree.", countName);
        if (knots.IsEmpty)
            return;
        if (knots.Length != count + degree + 1)
            throw new ArgumentException("The expanded knot vector must match the requested degree and control count.", knotsName);
        SplineBasis.ValidateKnots(knots, degree, count, knotsName);
    }

    private static double[][] SolveScatteredFit(DenseMatrix coefficients, double[][] rhs)
    {
        const double tolerance = 6e-8;
        if (!coefficients.TryFactorSvd(out var svd) || !HasUsableScatteredSingularValue(svd.SingularValues, tolerance))
            throw new ArithmeticException("The scattered surface fit could not factor its sample equations.");
        var solution = new double[3][];
        for (var axis = 0; axis < solution.Length; axis++)
        {
            solution[axis] = new double[coefficients.ColumnCount];
            if (!svd.TrySolve(rhs[axis], solution[axis], tolerance * (svd.RowCount - 1) / svd.RowCount))
                throw new ArithmeticException("The scattered surface fit could not solve its sample equations.");
        }
        return solution;
    }

    private static bool HasUsableScatteredSingularValue(ReadOnlySpan<double> singularValues, double tolerance)
    {
        foreach (var value in singularValues)
            if (value > tolerance)
                return true;
        return false;
    }
}
