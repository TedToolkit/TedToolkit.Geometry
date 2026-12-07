// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmEvalNFunctionsObject::ComputeJacobian, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Computes square finite-difference Jacobians for systems of equations.</summary>
public static class NumericalJacobian
{
    private const double DifferenceScale = 1e-6;
    private const double MinimumSpacing = 1e-12;

    /// <summary>Approximates each partial derivative with the native two-point stencil.</summary>
    /// <param name="evaluate">The system callback. It receives a null Jacobian for the perturbation samples.</param>
    /// <param name="parameters">The point at which to compute the Jacobian.</param>
    /// <param name="destination">The square matrix with one row and one column per parameter.</param>
    /// <param name="domain">Optional intervals used to clamp the two sample coordinates to their stored endpoints.</param>
    /// <returns>Whether the stencil could evaluate every column. Failure preserves the destination.</returns>
    /// <remarks>
    /// Rows correspond to equations and columns to parameters. The spacing is based on the
    /// magnitude of the parameter. Clamping can produce a one-sided stencil. The input parameters
    /// are preserved, and callback exceptions propagate.
    /// </remarks>
    /// <exception cref="ArgumentNullException">The callback or destination is null.</exception>
    public static bool TryCompute(LocalSystemFunction evaluate, ReadOnlySpan<double> parameters,
        DenseMatrix destination, ParameterDomain? domain = null)
    {
        ArgumentNullException.ThrowIfNull(evaluate);
        ArgumentNullException.ThrowIfNull(destination);
        var size = parameters.Length;
        if (size == 0 || destination.RowCount != size || destination.ColumnCount != size
            || (domain is not null && domain.Dimension != size) || !LocalSolverNd.AllFinite(parameters))
            return false;

        var sample = parameters.ToArray();
        var low = new double[size];
        var high = new double[size];
        var coefficients = new DenseMatrix(size, size);
        for (var column = 0; column < size; column++)
        {
            var original = sample[column];
            var delta = DifferenceScale * (1.0 + Math.Abs(original));
            var minimum = original - delta;
            var maximum = original + delta;
            if (domain is not null)
            {
                var interval = domain[column];
                minimum = interval.Clamp(minimum);
                maximum = interval.Clamp(maximum);
            }

            sample[column] = minimum;
            if (!double.IsFinite(minimum) || !evaluate(sample, low, null, domain, out _) || !LocalSolverNd.AllFinite(low))
                return false;
            sample[column] = maximum;
            if (!double.IsFinite(maximum) || !evaluate(sample, high, null, domain, out _) || !LocalSolverNd.AllFinite(high))
                return false;
            sample[column] = original;

            var spacing = maximum - minimum;
            if (Math.Abs(spacing) < MinimumSpacing)
                return false;
            for (var row = 0; row < size; row++)
            {
                var derivative = (high[row] - low[row]) / spacing;
                if (!double.IsFinite(derivative))
                    return false;
                coefficients[row, column] = derivative;
            }
        }
        destination.CopyFrom(coefficients);
        return true;
    }
}
