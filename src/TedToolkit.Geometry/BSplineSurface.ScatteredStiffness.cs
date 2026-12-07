// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the unconstrained stiffness adjustment in NL_SrfLstSqFit.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private static double[][] SolveRegularizedScatteredFit(DenseMatrix coefficients, double[][] rhs,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, int degreeU, int degreeV)
    {
        const double pointStiffness = 1e10;
        var count = coefficients.ColumnCount;
        var normal = new DenseMatrix(count, count);
        var solution = new[] { new double[count], new double[count], new double[count] };
        var projected = new[] { new double[count], new double[count], new double[count] };
        for (var i = 0; i < count; i++)
        {
            for (var row = 0; row < coefficients.RowCount; row++)
            {
                var scaled = pointStiffness * coefficients[row, i];
                for (var axis = 0; axis < projected.Length; axis++)
                    projected[axis][i] += scaled * rhs[axis][row];
            }
            for (var j = i; j < count; j++)
            {
                var sum = 0d;
                for (var row = 0; row < coefficients.RowCount; row++)
                    sum += pointStiffness * coefficients[row, i] * coefficients[row, j];
                normal[i, j] = sum;
                normal[j, i] = sum;
            }
        }

        AddScatteredStiffness(normal, knotsU, knotsV, degreeU, degreeV);
        if (normal.FactorLu(out var factor) != LinearSolveStatus.Success || factor is null)
            throw new ArithmeticException("The regularized scattered surface equations could not be factored.");
        for (var axis = 0; axis < solution.Length; axis++)
            if (factor.Solve(projected[axis], solution[axis]) != LinearSolveStatus.Success)
                throw new ArithmeticException("The regularized scattered surface equations could not be solved.");
        return solution;
    }

    private static void AddScatteredStiffness(DenseMatrix target,
        ReadOnlySpan<double> knotsU, ReadOnlySpan<double> knotsV, int degreeU, int degreeV)
    {
        var u = IntegrateScatteredBasis(knotsU, degreeU);
        var v = IntegrateScatteredBasis(knotsV, degreeV);
        var countU = u.Value.RowCount;
        var countV = v.Value.RowCount;
        for (var j = 0; j < countV; j++)
            for (var l = Math.Max(0, j - degreeV); l <= Math.Min(countV - 1, j + degreeV); l++)
                for (var i = 0; i < countU; i++)
                    for (var k = Math.Max(0, i - degreeU); k <= Math.Min(countU - 1, i + degreeU); k++)
                    {
                        // Tensor-product basis integrals factor into independent U and V integrals.
                        var stretch = u.First[i, k] * v.Value[j, l] + u.Value[i, k] * v.First[j, l];
                        var bend = u.Second[i, k] * v.Value[j, l] + u.Value[i, k] * v.Second[j, l];
                        target[j * countU + i, l * countU + k] += stretch + 10 * bend;
                    }
    }

    private static (DenseMatrix Value, DenseMatrix First, DenseMatrix Second) IntegrateScatteredBasis(
        ReadOnlySpan<double> knots, int degree)
    {
        var count = knots.Length - degree - 1;
        var valueIntegral = new DenseMatrix(count, count);
        var firstIntegral = new DenseMatrix(count, count);
        var secondIntegral = new DenseMatrix(count, count);
        var value = new double[degree + 1];
        var first = new double[degree + 1];
        var second = new double[degree + 1];
        var rows = new double[3 * (degree + 1)];
        var lowerFirst = new double[degree];
        var rule = GaussLegendreRule.GetNodes(GaussLegendreRule.GetPointCount(10));
        for (var span = degree; span < count; span++)
        {
            var half = (knots[span + 1] - knots[span]) / 2;
            if (half == 0)
                continue;
            var middle = knots[span] + half;
            foreach (var node in rule)
            {
                var parameter = middle + half * node.Location;
                var weight = half * node.Weight;
                SplineBasis.Evaluate(knots, parameter, value, first);
                if (degree > 1)
                {
                    SplineBasis.EvaluateDegreeRows(knots, parameter, span, degree, degree - 2, rows);
                    var lower = rows.AsSpan(2 * (degree + 1), degree - 1);
                    DifferentiateScatteredBasis(knots, span, degree - 1, lower, lowerFirst);
                    DifferentiateScatteredBasis(knots, span, degree, lowerFirst, second);
                }
                var start = span - degree;
                for (var i = 0; i <= degree; i++)
                    for (var j = 0; j <= degree; j++)
                    {
                        valueIntegral[start + i, start + j] += weight * (value[i] * value[j]);
                        firstIntegral[start + i, start + j] += weight * (first[i] * first[j]);
                        secondIntegral[start + i, start + j] += weight * (second[i] * second[j]);
                    }
            }
        }
        return (valueIntegral, firstIntegral, secondIntegral);
    }

    private static void DifferentiateScatteredBasis(ReadOnlySpan<double> knots, int span, int degree,
        ReadOnlySpan<double> lower, Span<double> derivative)
    {
        var previous = 0d;
        for (var i = 0; i < degree; i++)
        {
            var upper = span + i + 1;
            var term = lower[i] / (knots[upper] - knots[upper - degree]);
            derivative[i] = degree * (previous - term);
            previous = term;
        }
        derivative[degree] = degree * previous;
    }
}
