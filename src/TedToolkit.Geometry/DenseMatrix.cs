// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmMatrix.h and SmMatrix.cpp, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A mutable, double-precision matrix with owned row-major storage.</summary>
public sealed partial class DenseMatrix
{
    private const double EffectiveZero = 1e-12;
    private double[] _values;

    /// <summary>Creates a zero-filled matrix with the specified dimensions.</summary>
    /// <exception cref="ArgumentOutOfRangeException">Either dimension is negative.</exception>
    /// <exception cref="OverflowException">The product of the dimensions exceeds the storage index range.</exception>
    public DenseMatrix(int rowCount, int columnCount)
    {
        _values = new double[ElementCount(rowCount, columnCount)];
        RowCount = rowCount;
        ColumnCount = columnCount;
    }

    /// <summary>Copies row-major coefficients into a matrix of the specified dimensions.</summary>
    /// <exception cref="ArgumentException">The coefficient count differs from the product of the dimensions.</exception>
    public DenseMatrix(int rowCount, int columnCount, ReadOnlySpan<double> coefficients)
    {
        if (coefficients.Length != ElementCount(rowCount, columnCount))
            throw new ArgumentException("The coefficient count must match the matrix size.", nameof(coefficients));
        RowCount = rowCount;
        ColumnCount = columnCount;
        _values = coefficients.ToArray();
    }

    /// <summary>Copies three row vectors into a 3×3 matrix.</summary>
    public static DenseMatrix FromRows(Vector3d first, Vector3d second, Vector3d third) =>
        new(3, 3, [first.X, first.Y, first.Z, second.X, second.Y, second.Z, third.X, third.Y, third.Z]);

    /// <summary>The number of rows.</summary>
    public int RowCount { get; private set; }

    /// <summary>The number of columns.</summary>
    public int ColumnCount { get; private set; }

    /// <summary>Gets or sets a coefficient by zero-based row and column indices.</summary>
    /// <exception cref="ArgumentOutOfRangeException">Either index falls outside the matrix.</exception>
    public double this[int row, int column]
    {
        get => _values[Index(row, column)];
        set => _values[Index(row, column)] = value;
    }

    /// <summary>Gets or sets a coefficient by zero-based position in row-major order.</summary>
    public double this[int index]
    {
        get => _values[index];
        set => _values[index] = value;
    }

    /// <summary>Returns a writable view of the selected row.</summary>
    /// <remarks>Changing the dimensions replaces the array and detaches previously returned views.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The row falls outside the matrix.</exception>
    public Span<double> GetRowSpan(int row)
    {
        ValidateIndex(row, RowCount, nameof(row));
        return _values.AsSpan(row * ColumnCount, ColumnCount);
    }

    /// <summary>Copies the coefficients in row-major order.</summary>
    /// <exception cref="ArgumentException">The destination has insufficient space.</exception>
    public void CopyTo(Span<double> destination) => _values.AsSpan().CopyTo(destination);

    /// <summary>Creates an independent copy of this matrix.</summary>
    public DenseMatrix Clone() => new(RowCount, ColumnCount, _values);

    /// <summary>
    /// Changes the dimensions and initializes the new storage to zero. The current
    /// coefficients are preserved when both dimensions stay the same.
    /// </summary>
    public void Resize(int rowCount, int columnCount)
    {
        if (RowCount == rowCount && ColumnCount == columnCount)
            return;

        _values = new double[ElementCount(rowCount, columnCount)];
        RowCount = rowCount;
        ColumnCount = columnCount;
    }

    /// <summary>Replaces the dimensions and contents with an independent copy of the source.</summary>
    public void CopyFrom(DenseMatrix source)
    {
        ArgumentNullException.ThrowIfNull(source);
        Resize(source.RowCount, source.ColumnCount);
        source.CopyTo(_values);
    }

    /// <summary>Returns the largest absolute coefficient, or zero for an empty matrix.</summary>
    public double GetMaximumMagnitude()
    {
        var maximum = 0.0;
        foreach (var value in _values)
        {
            if (Math.Abs(value) > maximum)
                maximum = Math.Abs(value);
        }
        return maximum;
    }

    /// <summary>Returns the largest absolute diagonal coefficient, or zero for an empty diagonal.</summary>
    public double GetMaximumDiagonalMagnitude()
    {
        var maximum = 0.0;
        var length = Math.Min(RowCount, ColumnCount);
        for (var i = 0; i < length; i++)
        {
            var value = Math.Abs(_values[i * ColumnCount + i]);
            if (value > maximum)
                maximum = value;
        }
        return maximum;
    }

    /// <summary>Tests a nonempty square matrix for symmetry to SMLib's absolute tolerance.</summary>
    public bool IsSymmetric()
    {
        if (RowCount == 0 || RowCount != ColumnCount)
            return false;

        for (var row = 0; row < RowCount; row++)
        for (var column = row + 1; column < ColumnCount; column++)
        {
            if (!(Math.Abs(this[row, column] - this[column, row]) <= EffectiveZero))
                return false;
        }
        return true;
    }

    /// <summary>Compares the dimensions and corresponding coefficients using an absolute tolerance.</summary>
    public bool IsApproximatelyEqualTo(DenseMatrix other, double tolerance = 1e-8)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (ReferenceEquals(this, other))
            return true;
        if (RowCount != other.RowCount || ColumnCount != other.ColumnCount)
            return false;

        for (var i = 0; i < _values.Length; i++)
        {
            if (!(Math.Abs(_values[i] - other._values[i]) <= tolerance))
                return false;
        }
        return true;
    }

    /// <summary>Sets all coefficients to zero.</summary>
    public void Clear() => Array.Clear(_values);

    /// <summary>Sets a square matrix to identity. Returns false for rectangular input.</summary>
    public bool TrySetIdentity()
    {
        if (RowCount != ColumnCount)
            return false;

        Clear();
        for (var row = 0; row < RowCount; row++)
            _values[row * ColumnCount + row] = 1;
        return true;
    }

    /// <summary>Exchanges two rows. An invalid index returns false and preserves the matrix.</summary>
    public bool TrySwapRows(int firstRow, int secondRow)
    {
        if ((uint)firstRow >= (uint)RowCount || (uint)secondRow >= (uint)RowCount)
            return false;
        if (firstRow != secondRow)
            SwapCoefficients(GetRowSpan(firstRow), GetRowSpan(secondRow));
        return true;
    }

    /// <summary>Returns the sum of two matrices with matching dimensions.</summary>
    /// <exception cref="ArgumentException">The matrix dimensions differ.</exception>
    public DenseMatrix Add(DenseMatrix other) => Combine(other, subtract: false);

    /// <summary>Returns the difference of two matrices with matching dimensions.</summary>
    /// <exception cref="ArgumentException">The matrix dimensions differ.</exception>
    public DenseMatrix Subtract(DenseMatrix other) => Combine(other, subtract: true);

    /// <summary>Returns the product of this matrix and another matrix.</summary>
    /// <exception cref="ArgumentException">The inner dimensions differ.</exception>
    public DenseMatrix Multiply(DenseMatrix other)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (ColumnCount != other.RowCount)
            throw new ArgumentException("The inner dimensions must match.", nameof(other));

        var result = new DenseMatrix(RowCount, other.ColumnCount);
        for (var row = 0; row < RowCount; row++)
        {
            var left = GetRowSpan(row);
            var destination = result.GetRowSpan(row);
            for (var k = 0; k < ColumnCount; k++)
            {
                var right = other.GetRowSpan(k);
                for (var column = 0; column < destination.Length; column++)
                    destination[column] += left[k] * right[column];
            }
        }
        return result;
    }

    /// <summary>Returns the product of this matrix and a column vector.</summary>
    /// <exception cref="ArgumentException">The vector length differs from the column count.</exception>
    public double[] Multiply(ReadOnlySpan<double> vector)
    {
        if (vector.Length != ColumnCount)
            throw new ArgumentException("The vector length must match the matrix column count.", nameof(vector));

        var result = new double[RowCount];
        for (var row = 0; row < RowCount; row++)
        {
            var coefficients = GetRowSpan(row);
            for (var column = 0; column < ColumnCount; column++)
                result[row] += coefficients[column] * vector[column];
        }
        return result;
    }

    /// <summary>Scales every coefficient in this matrix.</summary>
    public void Scale(double factor)
    {
        for (var i = 0; i < _values.Length; i++)
            _values[i] *= factor;
    }

    /// <summary>Returns a new matrix with rows and columns exchanged.</summary>
    public DenseMatrix Transpose()
    {
        var result = new DenseMatrix(ColumnCount, RowCount);
        for (var row = 0; row < RowCount; row++)
        for (var column = 0; column < ColumnCount; column++)
            result._values[column * RowCount + row] = _values[row * ColumnCount + column];
        return result;
    }

    private DenseMatrix Combine(DenseMatrix other, bool subtract)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (RowCount != other.RowCount || ColumnCount != other.ColumnCount)
            throw new ArgumentException("The matrix dimensions must match.", nameof(other));

        var result = new DenseMatrix(RowCount, ColumnCount);
        for (var i = 0; i < _values.Length; i++)
            result._values[i] = subtract ? _values[i] - other._values[i] : _values[i] + other._values[i];
        return result;
    }

    private int Index(int row, int column)
    {
        ValidateIndex(row, RowCount, nameof(row));
        ValidateIndex(column, ColumnCount, nameof(column));
        return row * ColumnCount + column;
    }

    private static void ValidateIndex(int index, int count, string parameter)
    {
        if ((uint)index >= (uint)count)
            throw new ArgumentOutOfRangeException(parameter);
    }

    private static int ElementCount(int rowCount, int columnCount)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(rowCount);
        ArgumentOutOfRangeException.ThrowIfNegative(columnCount);
        return checked(rowCount * columnCount);
    }

    internal static void SwapCoefficients(Span<double> first, Span<double> second)
    {
        for (var i = 0; i < first.Length; i++)
            (first[i], second[i]) = (second[i], first[i]);
    }
}
