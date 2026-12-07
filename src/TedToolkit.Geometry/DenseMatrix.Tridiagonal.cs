// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the symmetric Householder and QL steps in N_RealMatrixEigenValuesVectors, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class DenseMatrix
{
    // Keep the native eigenvector signs for algorithms that use the columns to orient parameters.
    internal bool TryGetTridiagonalEigensystem(Span<double> eigenvalues, out DenseMatrix vectors)
    {
        var size = RowCount;
        vectors = Clone();
        if (size == 0 || size != ColumnCount || eigenvalues.Length < size)
            return false;
        var subdiagonal = new double[size];

        for (var i = size - 1; i > 0; i--)
        {
            var last = i - 1;
            var norm = 0d;
            var rowScale = 0d;
            if (last > 0)
                for (var k = 0; k <= last; k++)
                    rowScale += Math.Abs(vectors[i, k]);
            if (rowScale == 0)
                subdiagonal[i] = vectors[i, last];
            else
            {
                for (var k = 0; k <= last; k++)
                {
                    vectors[i, k] /= rowScale;
                    norm += vectors[i, k] * vectors[i, k];
                }
                var lastCoordinate = vectors[i, last];
                var reflector = lastCoordinate >= 0 ? -Math.Sqrt(norm) : Math.Sqrt(norm);
                subdiagonal[i] = rowScale * reflector;
                norm -= lastCoordinate * reflector;
                vectors[i, last] = lastCoordinate - reflector;

                var projection = 0d;
                for (var j = 0; j <= last; j++)
                {
                    vectors[j, i] = vectors[i, j] / norm;
                    var dot = 0d;
                    for (var k = 0; k <= j; k++)
                        dot += vectors[j, k] * vectors[i, k];
                    for (var k = j + 1; k <= last; k++)
                        dot += vectors[k, j] * vectors[i, k];
                    subdiagonal[j] = dot / norm;
                    projection += subdiagonal[j] * vectors[i, j];
                }
                var correction = projection / (2 * norm);
                for (var j = 0; j <= last; j++)
                {
                    var value = vectors[i, j];
                    subdiagonal[j] -= correction * value;
                    for (var k = 0; k <= j; k++)
                        vectors[j, k] -= value * subdiagonal[k] + subdiagonal[j] * vectors[i, k];
                }
            }
            eigenvalues[i] = norm;
        }

        eigenvalues[0] = 0;
        for (var i = 0; i < size; i++)
        {
            if (eigenvalues[i] != 0)
                for (var j = 0; j < i; j++)
                {
                    var dot = 0d;
                    for (var k = 0; k < i; k++)
                        dot += vectors[i, k] * vectors[k, j];
                    for (var k = 0; k < i; k++)
                        vectors[k, j] -= dot * vectors[k, i];
                }
            eigenvalues[i] = vectors[i, i];
            vectors[i, i] = 1;
            for (var j = 0; j < i; j++)
                vectors[j, i] = vectors[i, j] = 0;
        }

        subdiagonal.AsSpan(1).CopyTo(subdiagonal);
        subdiagonal[^1] = 0;
        for (var first = 0; first < size; first++)
        {
            var converged = false;
            for (var iteration = 0; iteration <= 30; iteration++)
            {
                var last = first;
                for (; last < size - 1; last++)
                {
                    var sum = Math.Abs(eigenvalues[last]) + Math.Abs(eigenvalues[last + 1]);
                    if (Math.Abs(subdiagonal[last]) + sum == sum)
                        break;
                }
                if (last == first)
                {
                    converged = double.IsFinite(eigenvalues[first]);
                    break;
                }
                if (iteration == 30)
                    break;
                ShiftTridiagonalBlock(vectors, eigenvalues, subdiagonal, first, last);
            }
            if (!converged)
                return false;
        }
        return true;
    }

    private static void ShiftTridiagonalBlock(DenseMatrix vectors, Span<double> diagonal, Span<double> subdiagonal,
        int first, int last)
    {
        var shift = (diagonal[first + 1] - diagonal[first]) / (2 * subdiagonal[first]);
        var radius = TridiagonalHypot(shift, 1);
        var g = diagonal[last] - diagonal[first] +
            subdiagonal[first] / (shift + (shift >= 0 ? radius : -radius));
        var sine = 1d;
        var cosine = 1d;
        var displacement = 0d;
        const double smallestNormal = 2.2250738585072014e-308;
        for (var i = last - 1; i >= first; i--)
        {
            var f = sine * subdiagonal[i];
            var b = cosine * subdiagonal[i];
            radius = TridiagonalHypot(f, g);
            subdiagonal[i + 1] = radius;
            if (radius <= smallestNormal)
            {
                diagonal[i + 1] -= displacement;
                subdiagonal[last] = 0;
                return;
            }
            sine = f / radius;
            cosine = g / radius;
            g = diagonal[i + 1] - displacement;
            radius = (diagonal[i] - g) * sine + 2 * cosine * b;
            displacement = sine * radius;
            diagonal[i + 1] = g + displacement;
            g = cosine * radius - b;
            for (var k = 0; k < vectors.RowCount; k++)
            {
                var right = vectors[k, i + 1];
                vectors[k, i + 1] = sine * vectors[k, i] + cosine * right;
                vectors[k, i] = cosine * vectors[k, i] - sine * right;
            }
        }
        diagonal[first] -= displacement;
        subdiagonal[first] = g;
        subdiagonal[last] = 0;
    }

    private static double TridiagonalHypot(double first, double second)
    {
        var a = Math.Abs(first);
        var b = Math.Abs(second);
        var largest = Math.Max(a, b);
        if (largest == 0)
            return 0;
        var ratio = Math.Min(a, b) / largest;
        return largest * Math.Sqrt(1 + ratio * ratio);
    }
}
