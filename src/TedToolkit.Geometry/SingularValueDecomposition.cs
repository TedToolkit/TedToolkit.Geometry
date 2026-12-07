// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmMatrix::SVDecompose and SolveWithSVDMatrices, USD BRep v1.0.2.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Represents immutable thin factors U, singular values, and V such that A = U diag(s) Vᵀ.</summary>
public sealed class SingularValueDecomposition
{
    private const int MaxQrIterations = 30;
    private readonly DenseMatrix _left;
    private readonly double[] _singularValues;
    private readonly DenseMatrix _right;

    private SingularValueDecomposition(DenseMatrix left, double[] singularValues, DenseMatrix right)
    {
        _left = left;
        _singularValues = singularValues;
        _right = right;
    }

    /// <summary>Gets the number of rows in the factored matrix.</summary>
    public int RowCount => _left.RowCount;

    /// <summary>Gets the number of columns in the factored matrix and the number of singular values.</summary>
    public int ColumnCount => _left.ColumnCount;

    /// <summary>Gets the nonnegative singular values in the same order as the columns of U and V.</summary>
    public ReadOnlySpan<double> SingularValues => _singularValues;

    /// <summary>Returns an independent copy of the thin matrix U with orthonormal columns.</summary>
    /// <returns>A matrix of size <see cref="RowCount"/> by <see cref="ColumnCount"/>.</returns>
    public DenseMatrix GetLeftVectors() => _left.Clone();

    /// <summary>Returns an independent copy of the orthogonal matrix V.</summary>
    /// <returns>A square matrix of order <see cref="ColumnCount"/>.</returns>
    public DenseMatrix GetRightVectors() => _right.Clone();

    /// <summary>Solves a square or overdetermined system with the stored factors.</summary>
    /// <param name="rightHandSide">The right-hand side with one value per matrix row.</param>
    /// <param name="solution">The destination with space for at least one value per matrix column.</param>
    /// <param name="singularValueTolerance">The finite, nonnegative SMLib tolerance used when truncation is enabled.</param>
    /// <param name="truncateSmallSingularValues">Whether to omit singular values below the adaptive cutoff.</param>
    /// <returns>Whether the dimensions, tolerance, and largest singular value permit the requested solve.</returns>
    /// <remarks>
    /// With truncation enabled, the solve fails when the largest singular value is below the tolerance.
    /// The cutoff is the largest singular value times the row count times the tolerance. Only this solve
    /// applies the cutoff. Exact zero singular values are always omitted. The spans may overlap.
    /// On failure the destination is preserved. Only the first <see cref="ColumnCount"/> entries are written.
    /// </remarks>
    public bool TrySolve(ReadOnlySpan<double> rightHandSide, Span<double> solution,
        double singularValueTolerance = 6e-8, bool truncateSmallSingularValues = true)
    {
        if (rightHandSide.Length != RowCount || solution.Length < ColumnCount)
            return false;

        var cutoff = 0.0;
        if (truncateSmallSingularValues)
        {
            if (!double.IsFinite(singularValueTolerance) || singularValueTolerance < 0)
                return false;

            var largest = 0.0;
            foreach (var value in _singularValues)
                largest = Math.Max(largest, value);
            if (largest < singularValueTolerance)
                return false;
            cutoff = largest * RowCount * singularValueTolerance;
        }

        var projected = new double[ColumnCount];
        for (var column = 0; column < ColumnCount; column++)
        {
            var value = _singularValues[column];
            if (value == 0.0 || value < cutoff)
                continue;

            var sum = 0.0;
            for (var row = 0; row < RowCount; row++)
                sum += _left[row, column] * rightHandSide[row];
            projected[column] = sum / value;
        }

        for (var row = 0; row < ColumnCount; row++)
        {
            var sum = 0.0;
            for (var column = 0; column < ColumnCount; column++)
                sum += _right[row, column] * projected[column];
            solution[row] = sum;
        }
        return true;
    }

    internal static bool TryCreate(DenseMatrix left, [NotNullWhen(true)] out SingularValueDecomposition? decomposition)
    {
        decomposition = null;
        var size = left.ColumnCount;
        var diagonal = new double[size];
        var superdiagonal = new double[size];
        var right = new DenseMatrix(size, size);
        var norm = ReduceToBidiagonal(left, diagonal, superdiagonal);
        if (!double.IsFinite(norm))
            return false;

        AccumulateRight(left, right, superdiagonal);
        AccumulateLeft(left, diagonal);

        if (!TryDiagonalize(left, right, diagonal, superdiagonal, norm) || !IsFinite(left) || !IsFinite(right))
            return false;

        decomposition = new(left, diagonal, right);
        return true;
    }

    private static double ReduceToBidiagonal(DenseMatrix left, double[] diagonal, double[] superdiagonal)
    {
        var norm = 0.0;
        var previousRowTerm = 0.0;
        for (var i = 0; i < diagonal.Length; i++)
        {
            superdiagonal[i] = previousRowTerm;
            diagonal[i] = ReduceColumn(left, i);
            previousRowTerm = ReduceRow(left, i, superdiagonal);
            norm = Math.Max(norm, Math.Abs(diagonal[i]) + Math.Abs(superdiagonal[i]));
        }
        return norm;
    }

    private static double ReduceColumn(DenseMatrix left, int i)
    {
        var scale = 0.0;
        for (var row = i; row < left.RowCount; row++)
            scale += Math.Abs(left[row, i]);
        if (scale == 0.0)
            return 0.0;

        var sum = 0.0;
        for (var row = i; row < left.RowCount; row++)
        {
            left[row, i] /= scale;
            sum += left[row, i] * left[row, i];
        }
        var pivot = left[i, i];
        var reflection = -CopySign(Math.Sqrt(sum), pivot);
        var divisor = pivot * reflection - sum;
        left[i, i] = pivot - reflection;

        for (var column = i + 1; column < left.ColumnCount; column++)
        {
            sum = 0.0;
            for (var row = i; row < left.RowCount; row++)
                sum += left[row, i] * left[row, column];
            var factor = sum / divisor;
            for (var row = i; row < left.RowCount; row++)
                left[row, column] += factor * left[row, i];
        }

        for (var row = i; row < left.RowCount; row++)
            left[row, i] *= scale;
        return scale * reflection;
    }

    private static double ReduceRow(DenseMatrix left, int i, double[] superdiagonal)
    {
        var scale = 0.0;
        var first = i + 1;
        for (var column = first; column < left.ColumnCount; column++)
            scale += Math.Abs(left[i, column]);
        if (scale == 0.0)
            return 0.0;

        var sum = 0.0;
        for (var column = first; column < left.ColumnCount; column++)
        {
            left[i, column] /= scale;
            sum += left[i, column] * left[i, column];
        }
        var pivot = left[i, first];
        var reflection = -CopySign(Math.Sqrt(sum), pivot);
        var divisor = pivot * reflection - sum;
        left[i, first] = pivot - reflection;

        for (var column = first; column < left.ColumnCount; column++)
            superdiagonal[column] = left[i, column] / divisor;
        for (var row = first; row < left.RowCount; row++)
        {
            sum = 0.0;
            for (var column = first; column < left.ColumnCount; column++)
                sum += left[row, column] * left[i, column];
            for (var column = first; column < left.ColumnCount; column++)
                left[row, column] += sum * superdiagonal[column];
        }
        for (var column = first; column < left.ColumnCount; column++)
            left[i, column] *= scale;
        return scale * reflection;
    }

    private static void AccumulateRight(DenseMatrix left, DenseMatrix right, double[] superdiagonal)
    {
        for (var i = right.ColumnCount - 1; i >= 0; i--)
        {
            var first = i + 1;
            if (first < right.ColumnCount && superdiagonal[first] != 0.0)
            {
                for (var row = first; row < right.RowCount; row++)
                    right[row, i] = (left[i, row] / left[i, first]) / superdiagonal[first];

                for (var column = first; column < right.ColumnCount; column++)
                {
                    var sum = 0.0;
                    for (var row = first; row < right.RowCount; row++)
                        sum += left[i, row] * right[row, column];
                    for (var row = first; row < right.RowCount; row++)
                        right[row, column] += sum * right[row, i];
                }

                for (var row = first; row < right.RowCount; row++)
                    right[row, i] = 0.0;
            }
            right[i, i] = 1.0;
        }
    }

    private static void AccumulateLeft(DenseMatrix left, double[] diagonal)
    {
        for (var i = diagonal.Length - 1; i >= 0; i--)
        {
            var first = i + 1;
            left.GetRowSpan(i)[first..].Clear();
            if (diagonal[i] != 0.0)
            {
                var reciprocal = 1.0 / diagonal[i];
                for (var column = first; column < left.ColumnCount; column++)
                {
                    var sum = 0.0;
                    for (var row = first; row < left.RowCount; row++)
                        sum += left[row, i] * left[row, column];
                    var factor = (sum / left[i, i]) * reciprocal;
                    for (var row = i; row < left.RowCount; row++)
                        left[row, column] += factor * left[row, i];
                }
                for (var row = i; row < left.RowCount; row++)
                    left[row, i] *= reciprocal;
            }
            else
            {
                for (var row = i; row < left.RowCount; row++)
                    left[row, i] = 0.0;
            }
            left[i, i] += 1.0;
        }
    }

    private static bool TryDiagonalize(DenseMatrix left, DenseMatrix right, double[] diagonal, double[] superdiagonal, double norm)
    {
        for (var end = diagonal.Length - 1; end >= 0; end--)
        {
            var iterations = 0;
            while (true)
            {
                var start = end;
                while (start > 0 && !IsNegligible(superdiagonal[start], norm) && !IsNegligible(diagonal[start - 1], norm))
                    start--;

                if (start > 0 && !IsNegligible(superdiagonal[start], norm))
                    CancelSuperdiagonal(left, diagonal, superdiagonal, start, end, norm);

                if (start == end)
                {
                    if (!double.IsFinite(diagonal[end]))
                        return false;
                    if (diagonal[end] < 0.0)
                    {
                        diagonal[end] = -diagonal[end];
                        for (var row = 0; row < right.RowCount; row++)
                            right[row, end] = -right[row, end];
                    }
                    break;
                }

                if (iterations++ == MaxQrIterations)
                    return false;
                ApplyQrShift(left, right, diagonal, superdiagonal, start, end);
            }
        }
        return true;
    }

    private static void CancelSuperdiagonal(DenseMatrix left, double[] diagonal, double[] superdiagonal,
        int start, int end, double norm)
    {
        var sine = 1.0;
        for (var i = start; i <= end; i++)
        {
            var term = sine * superdiagonal[i];
            if (IsNegligible(term, norm))
                continue;

            var value = diagonal[i];
            diagonal[i] = SignedHypotenuse(term, value);
            var reciprocal = 1.0 / diagonal[i];
            var cosine = value * reciprocal;
            sine = -term * reciprocal;
            RotateColumns(left, start - 1, i, cosine, sine);
        }
    }

    private static void ApplyQrShift(DenseMatrix left, DenseMatrix right, double[] diagonal, double[] superdiagonal,
        int start, int end)
    {
        var x = diagonal[start];
        var y = diagonal[end - 1];
        var z = diagonal[end];
        var g = superdiagonal[end - 1];
        var h = superdiagonal[end];
        var shift = ((y - z) * (y + z) + (g - h) * (g + h)) / (2.0 * h * y);
        g = Math.Sqrt(shift * shift + 1.0);
        shift = ((x - z) * (x + z) + h * (y / (shift + CopySign(g, shift)) - h)) / x;

        var cosine = 1.0;
        var sine = 1.0;
        for (var column = start; column < end; column++)
        {
            var next = column + 1;
            g = superdiagonal[next];
            y = diagonal[next];
            h = sine * g;
            g = cosine * g;
            z = SignedHypotenuse(shift, h);
            superdiagonal[column] = z;
            cosine = shift / z;
            sine = h / z;
            shift = x * cosine + g * sine;
            g = g * cosine - x * sine;
            h = y * sine;
            y *= cosine;
            RotateColumns(right, column, next, cosine, sine);

            z = SignedHypotenuse(shift, h);
            diagonal[column] = z;
            if (z != 0.0)
            {
                var reciprocal = 1.0 / z;
                cosine = shift * reciprocal;
                sine = h * reciprocal;
            }
            shift = cosine * g + sine * y;
            x = cosine * y - sine * g;
            RotateColumns(left, column, next, cosine, sine);
        }

        superdiagonal[start] = 0.0;
        superdiagonal[end] = shift;
        diagonal[end] = x;
    }

    private static void RotateColumns(DenseMatrix matrix, int first, int second, double cosine, double sine)
    {
        for (var row = 0; row < matrix.RowCount; row++)
        {
            var a = matrix[row, first];
            var b = matrix[row, second];
            matrix[row, first] = a * cosine + b * sine;
            matrix[row, second] = b * cosine - a * sine;
        }
    }

    private static bool IsNegligible(double value, double norm) => Math.Abs(value) + norm == norm;

    private static bool IsFinite(DenseMatrix matrix)
    {
        for (var row = 0; row < matrix.RowCount; row++)
        foreach (var value in matrix.GetRowSpan(row))
        {
            if (!double.IsFinite(value))
                return false;
        }
        return true;
    }

    private static double CopySign(double magnitude, double sign) => sign >= 0 ? magnitude : -magnitude;

    // smos_Pythag retains the sign of the larger-magnitude term, which fixes the native rotation orientation.
    private static double SignedHypotenuse(double a, double b)
    {
        if (Math.Abs(a) > Math.Abs(b))
            (a, b) = (b, a);
        if (b == 0.0)
            return 0.0;

        var ratio = a / b;
        return b * Math.Sqrt(1.0 + ratio * ratio);
    }
}
