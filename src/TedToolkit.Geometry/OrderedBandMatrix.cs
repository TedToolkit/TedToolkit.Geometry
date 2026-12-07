// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Band in SolidCore's geom/ordered_solve.rs.

namespace TedToolkit.Geometry;

/// <summary>The outcome of an ordered solve of symmetric fitting equations.</summary>
public enum OrderedSolveStatus
{
    /// <summary>The solve completed and produced finite coordinates.</summary>
    Success,

    /// <summary>A right-hand side or destination has the wrong dimension.</summary>
    InvalidShape,

    /// <summary>A banded Cholesky pivot was not positive.</summary>
    BandSingular,

    /// <summary>Banded substitution produced a nonfinite solution.</summary>
    BandNonFinite,

    /// <summary>A dense Cholesky pivot was nonpositive or nonfinite.</summary>
    DenseSingular,

    /// <summary>Dense substitution produced a nonfinite solution.</summary>
    DenseNonFinite,

    /// <summary>Reconstructing a patch interior produced a nonfinite coordinate.</summary>
    BlockNonFinite,

    /// <summary>The shared coordinates exceeded the Schur system dimension limit.</summary>
    SharedLimit,
}

/// <summary>A symmetric banded matrix for ordered fitting equations.</summary>
public sealed class OrderedBandMatrix
{
    private readonly double[] _upper;
    private readonly int _stride;

    /// <summary>Creates an empty band matrix with the requested number of coordinates and upper half-bandwidth.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The order or half-bandwidth is outside the supported range.</exception>
    public OrderedBandMatrix(int order, int halfBandwidth)
    {
        OrderedNormalEquations.ValidateDimension(order, nameof(order));
        OrderedNormalEquations.ValidateDimension(halfBandwidth, nameof(halfBandwidth));
        Order = order;
        _stride = halfBandwidth + 1;
        _upper = new double[order * _stride];
    }

    /// <summary>Gets the number of coordinates.</summary>
    public int Order { get; }

    /// <summary>Gets the number of stored diagonals above the main diagonal.</summary>
    public int HalfBandwidth => _stride - 1;

    /// <summary>Accumulates a coefficient in the upper band.</summary>
    /// <remarks>Entries below the diagonal or above the declared band have no effect.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A coordinate index is outside the matrix.</exception>
    public void Add(int row, int column, double value)
    {
        OrderedNormalEquations.ValidateIndex(row, Order, nameof(row));
        OrderedNormalEquations.ValidateIndex(column, Order, nameof(column));
        AddUpper(row, column, value);
    }

    internal void AddUpper(int row, int column, double value)
    {
        var offset = column - row;
        if ((uint)offset < (uint)_stride)
            _upper[row * _stride + offset] += value;
    }

    /// <summary>Factors a snapshot of the band by rows for reuse across right-hand sides.</summary>
    /// <returns>The factor, or null when a pivot is not positive.</returns>
    public OrderedBandFactorization? Factor() => FactorRows(Order, _stride, (double[])_upper.Clone());

    /// <summary>Solves the banded equations and writes the solution on success.</summary>
    /// <remarks>The right-hand side and destination can overlap.</remarks>
    public OrderedSolveStatus Solve(ReadOnlySpan<double> rightHandSide, Span<double> solution)
    {
        if (rightHandSide.Length != Order || solution.Length < Order)
            return OrderedSolveStatus.InvalidShape;
        return Factor() is { } factor ? factor.Solve(rightHandSide, solution) : OrderedSolveStatus.BandSingular;
    }

    // A patch owns its assembled band exclusively and can give it to the factor.
    internal OrderedBandFactorization? FactorPatch() => FactorRows(Order, _stride, _upper);

    internal OrderedBandFactorization? FactorWithRelativePivot(double relativePivot)
    {
        var largest = 0d;
        for (var i = 0; i < Order; i++)
            largest = Math.Max(largest, Math.Abs(_upper[i * _stride]));
        return double.IsFinite(largest) ? FactorRows(Order, _stride, (double[])_upper.Clone(), largest * relativePivot) : null;
    }

    private static OrderedBandFactorization? FactorRows(int order, int stride, double[] upper, double minimumPivot = 0)
    {
        for (var row = 0; row < order; row++)
        {
            var start = row * stride;
            var diagonal = upper[start];
            if (!(diagonal > 0 && diagonal >= minimumPivot))
                return null;
            diagonal = Math.Sqrt(diagonal);
            upper[start] = diagonal;
            var end = Math.Min(row + stride, order);
            for (var column = row + 1; column < end; column++)
                upper[start + column - row] /= diagonal;
            for (var next = row + 1; next < end; next++)
            {
                var source = start + next - row;
                var coefficient = upper[source];
                if (coefficient == 0)
                    continue;
                var target = next * stride;
                for (var offset = 0; offset < end - next; offset++)
                    upper[target + offset] -= coefficient * upper[source + offset];
            }
        }
        return new(order, stride, upper);
    }
}

/// <summary>An immutable upper Cholesky factor of an ordered band matrix.</summary>
public sealed class OrderedBandFactorization
{
    private readonly int _stride;
    private readonly double[] _upper;

    internal OrderedBandFactorization(int order, int stride, double[] upper) => (Order, _stride, _upper) = (order, stride, upper);

    /// <summary>Gets the number of coordinates.</summary>
    public int Order { get; }

    /// <summary>Substitutes one right-hand side and writes the solution on success.</summary>
    /// <remarks>The right-hand side and destination can overlap.</remarks>
    public OrderedSolveStatus Solve(ReadOnlySpan<double> rightHandSide, Span<double> solution)
    {
        if (rightHandSide.Length != Order || solution.Length < Order)
            return OrderedSolveStatus.InvalidShape;
        var work = rightHandSide.ToArray();
        if (!Substitute(work))
            return OrderedSolveStatus.BandNonFinite;
        work.AsSpan().CopyTo(solution);
        return OrderedSolveStatus.Success;
    }

    internal bool Substitute(Span<double> values)
    {
        for (var row = 0; row < Order; row++)
        {
            var value = values[row];
            for (var k = Math.Max(0, row - _stride + 1); k < row; k++)
                value -= _upper[k * _stride + row - k] * values[k];
            values[row] = value / _upper[row * _stride];
        }
        for (var row = Order - 1; row >= 0; row--)
        {
            var value = values[row];
            for (var column = row + 1; column < Math.Min(Order, row + _stride); column++)
                value -= _upper[row * _stride + column - row] * values[column];
            values[row] = value / _upper[row * _stride];
            if (!double.IsFinite(values[row]))
                return false;
        }
        return true;
    }
}
