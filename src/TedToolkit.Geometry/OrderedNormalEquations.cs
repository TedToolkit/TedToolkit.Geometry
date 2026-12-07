// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Normal and the dense solve in SolidCore's geom/ordered_solve.rs.

namespace TedToolkit.Geometry;

/// <summary>Assembles and solves ordered normal equations for spline fitting.</summary>
/// <remarks>Add both symmetric halves of each off-diagonal entry. A solve works on a snapshot of the assembled coefficients.</remarks>
public sealed partial class OrderedNormalEquations
{
    /// <summary>The maximum supported number of scalar coordinates.</summary>
    public const int MaximumOrder = 18_000;

    /// <summary>The maximum number of shared coordinates in a block solve.</summary>
    public const int MaximumSharedUnknowns = 4_000;

    private readonly OrderedBandMatrix? _band;
    private readonly double[]? _dense;
    private readonly BlockAssembly? _blocks;

    /// <summary>Creates a banded system when four times the half-bandwidth is below the order, or a dense system otherwise.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The order or half-bandwidth is outside the supported range.</exception>
    public OrderedNormalEquations(int order, int halfBandwidth)
    {
        ValidateDimension(order, nameof(order));
        ValidateDimension(halfBandwidth, nameof(halfBandwidth));
        Order = order;
        if (4 * halfBandwidth < order)
            _band = new(order, halfBandwidth);
        else
            _dense = new double[order * order];
    }

    private OrderedNormalEquations(int?[] owners)
    {
        Order = owners.Length;
        _blocks = new(owners);
    }

    /// <summary>Gets the number of coordinates.</summary>
    public int Order { get; }

    /// <summary>Creates a system with patch-local coordinates and shared coordinates.</summary>
    /// <param name="owners">A patch ID per local coordinate, or null for a shared coordinate.</param>
    /// <returns>An assembly that eliminates local coordinates in patch-ID order.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The order or a patch ID is outside the supported range.</exception>
    public static OrderedNormalEquations CreateBlocks(ReadOnlySpan<int?> owners)
    {
        ValidateDimension(owners.Length, nameof(owners));
        foreach (var owner in owners)
            if (owner is int id)
                ValidateIndex(id, MaximumOrder, nameof(owners));
        return new(owners.ToArray());
    }

    /// <summary>Accumulates one entry in the assembled matrix.</summary>
    /// <remarks>For band storage it ignores coefficients outside the upper band. For other storage modes add both halves explicitly.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">A coordinate index is outside the matrix.</exception>
    public void Add(int row, int column, double value)
    {
        ValidateIndex(row, Order, nameof(row));
        ValidateIndex(column, Order, nameof(column));
        if (_dense is { } dense)
            dense[row * Order + column] += value;
        else if (_band is { } band)
            band.AddUpper(row, column, value);
        else
            _blocks!.Add(row, column, value);
    }

    /// <summary>Solves the assembled system and writes the solution on success.</summary>
    /// <remarks>The right-hand side and destination can overlap.</remarks>
    public OrderedSolveStatus Solve(ReadOnlySpan<double> rightHandSide, Span<double> solution) =>
        Solve(rightHandSide, solution, out _);

    /// <summary>Solves the system and also reports the Schur dimension after cross-patch promotion.</summary>
    /// <param name="rightHandSide">One value per coordinate.</param>
    /// <param name="solution">Room for one value per coordinate. Written on success and allowed to overlap the input.</param>
    /// <param name="sharedUnknownCount">The Schur dimension for a valid block solve, including one refused by the shared limit. Zero for other routes.</param>
    /// <returns>The solve status.</returns>
    public OrderedSolveStatus Solve(ReadOnlySpan<double> rightHandSide, Span<double> solution, out int sharedUnknownCount)
    {
        sharedUnknownCount = 0;
        if (rightHandSide.Length != Order || solution.Length < Order)
            return OrderedSolveStatus.InvalidShape;
        if (_band is { } band)
            return band.Solve(rightHandSide, solution);
        if (_blocks is { } blocks)
            return blocks.Solve(rightHandSide, solution, out sharedUnknownCount);

        var work = rightHandSide.ToArray();
        var status = SolveDense((double[])_dense!.Clone(), work);
        if (status == OrderedSolveStatus.Success)
            work.AsSpan().CopyTo(solution);
        return status;
    }

    internal static OrderedSolveStatus SolveDense(double[] lower, Span<double> values, double minimumPivot = 0)
    {
        var order = values.Length;
        for (var column = 0; column < order; column++)
        {
            var start = column * order;
            var diagonal = lower[start + column];
            for (var k = 0; k < column; k++)
                diagonal -= lower[start + k] * lower[start + k];
            if (!(diagonal > minimumPivot && double.IsFinite(diagonal)))
                return OrderedSolveStatus.DenseSingular;
            diagonal = Math.Sqrt(diagonal);
            lower[start + column] = diagonal;
            for (var row = column + 1; row < order; row++)
            {
                var target = row * order;
                var value = lower[target + column];
                for (var k = 0; k < column; k++)
                    value -= lower[target + k] * lower[start + k];
                lower[target + column] = value / diagonal;
            }
        }
        for (var row = 0; row < order; row++)
        {
            var value = values[row];
            for (var k = 0; k < row; k++)
                value -= lower[row * order + k] * values[k];
            values[row] = value / lower[row * order + row];
        }
        for (var row = order - 1; row >= 0; row--)
        {
            var value = values[row];
            for (var k = row + 1; k < order; k++)
                value -= lower[k * order + row] * values[k];
            values[row] = value / lower[row * order + row];
            if (!double.IsFinite(values[row]))
                return OrderedSolveStatus.DenseNonFinite;
        }
        return OrderedSolveStatus.Success;
    }

    internal static void ValidateDimension(int size, string name)
    {
        if ((uint)size > MaximumOrder)
            throw new ArgumentOutOfRangeException(name, "The dimension must be between zero and 18000.");
    }

    internal static void ValidateIndex(int index, int count, string name)
    {
        if ((uint)index >= (uint)count)
            throw new ArgumentOutOfRangeException(name);
    }
}
