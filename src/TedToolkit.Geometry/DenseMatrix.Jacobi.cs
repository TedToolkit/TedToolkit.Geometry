// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmMatrix::EigenSystemJacobiSolver and Compute3x3EigenVectors, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class DenseMatrix
{
    /// <summary>Computes the ascending eigensystem of a nonempty real symmetric matrix using Jacobi rotations.</summary>
    /// <remarks>Eigenvectors are stored as columns. The source matrix is preserved.</remarks>
    public bool TryGetSymmetricEigensystem(out double[] eigenvalues,
        [NotNullWhen(true)] out DenseMatrix? eigenvectors, out int rotationCount)
    {
        eigenvalues = [];
        eigenvectors = null;
        rotationCount = 0;
        if (!IsSymmetric())
            return false;

        var size = RowCount;
        var working = (double[])_values.Clone();
        var diagonal = new double[size];
        var average = new double[size];
        var correction = new double[size];
        var vectors = new DenseMatrix(size, size);
        vectors.TrySetIdentity();
        for (var i = 0; i < size; i++)
            diagonal[i] = average[i] = working[i * size + i];

        for (var sweep = 0; sweep < 50; sweep++)
        {
            var offDiagonal = 0.0;
            for (var row = 0; row < size; row++)
            for (var column = row + 1; column < size; column++)
                offDiagonal += Math.Abs(working[row * size + column]);

            if (offDiagonal < EffectiveZero)
            {
                SortEigenpairs(diagonal, vectors);
                eigenvalues = diagonal;
                eigenvectors = vectors;
                return true;
            }

            var threshold = sweep < 3 ? 0.2 * offDiagonal / (size * size) : 0.0;
            for (var p = 0; p < size; p++)
            for (var q = p + 1; q < size; q++)
            {
                var offset = p * size + q;
                var element = working[offset];
                var magnitude = 100 * Math.Abs(element);
                if (sweep >= 3 && IsNegligible(diagonal[p], magnitude) && IsNegligible(diagonal[q], magnitude))
                {
                    working[offset] = 0;
                    continue;
                }
                if (!(Math.Abs(element) > threshold))
                    continue;

                var gap = diagonal[q] - diagonal[p];
                double tangent;
                if (IsNegligible(gap, magnitude))
                {
                    tangent = element / gap;
                }
                else
                {
                    var theta = gap / 2 / element;
                    tangent = 1 / (Math.Abs(theta) + Math.Sqrt(1 + theta * theta));
                    if (theta < 0)
                        tangent = -tangent;
                }

                var cosine = 1 / Math.Sqrt(1 + tangent * tangent);
                var sine = tangent * cosine;
                var tau = sine / (1 + cosine);
                var delta = tangent * element;
                correction[p] -= delta;
                correction[q] += delta;
                diagonal[p] -= delta;
                diagonal[q] += delta;
                working[offset] = 0;

                // Rotate just the upper triangle of the symmetric working matrix.
                for (var j = 0; j < p; j++)
                    RotatePair(working, j * size + p, j * size + q, sine, tau);
                for (var j = p + 1; j < q; j++)
                    RotatePair(working, p * size + j, j * size + q, sine, tau);
                for (var j = q + 1; j < size; j++)
                    RotatePair(working, p * size + j, q * size + j, sine, tau);
                for (var j = 0; j < size; j++)
                    RotatePair(vectors._values, j * size + p, j * size + q, sine, tau);
                rotationCount++;
            }

            for (var i = 0; i < size; i++)
            {
                average[i] += correction[i];
                diagonal[i] = average[i];
                correction[i] = 0;
            }
        }
        return false;
    }

    /// <summary>Writes the eigenvalues and corresponding eigenvectors of a symmetric 3×3 matrix.</summary>
    /// <remarks>Each destination must have room for three entries.</remarks>
    public bool TryGetEigenvectors3x3(Span<double> eigenvalues, Span<Vector3d> eigenvectors)
    {
        if (RowCount != 3 || ColumnCount != 3 || eigenvalues.Length < 3 || eigenvectors.Length < 3 ||
            !TryGetSymmetricEigensystem(out var values, out var vectors, out _))
            return false;

        values.AsSpan().CopyTo(eigenvalues);
        for (var i = 0; i < 3; i++)
            eigenvectors[i] = new(vectors[0, i], vectors[1, i], vectors[2, i]);
        return true;
    }

    private static bool IsNegligible(double baseline, double magnitude)
    {
        var absolute = Math.Abs(baseline);
        return Math.Abs((absolute + magnitude) - absolute) <= EffectiveZero;
    }

    private static void RotatePair(double[] coefficients, int first, int second, double sine, double tau)
    {
        var a = coefficients[first];
        var b = coefficients[second];
        coefficients[first] = a - sine * (b + a * tau);
        coefficients[second] = b + sine * (a - b * tau);
    }

    private static void SortEigenpairs(double[] values, DenseMatrix vectors)
    {
        for (var i = 0; i + 1 < values.Length; i++)
        {
            var minimum = i;
            for (var j = i + 1; j < values.Length; j++)
            {
                if (values[j] < values[minimum])
                    minimum = j;
            }
            if (minimum == i)
                continue;

            (values[i], values[minimum]) = (values[minimum], values[i]);
            for (var row = 0; row < vectors.RowCount; row++)
            {
                var coefficients = vectors.GetRowSpan(row);
                (coefficients[i], coefficients[minimum]) = (coefficients[minimum], coefficients[i]);
            }
        }
    }
}
