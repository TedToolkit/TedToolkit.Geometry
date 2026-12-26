// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the banded solve in N_RealMatrixLuDecompose and N_RealMatrixForBack, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

internal sealed class SplineSolveException(GordonFitFailure cause, string message) : ArithmeticException(message)
{
    internal GordonFitFailure Cause { get; } = cause;
}

internal sealed class SplineCollocation
{
    private readonly int _halfBand;
    private readonly int _stride;
    private readonly double[] _coefficients;
    private readonly Vector3d[] _values;
    private readonly double[] _weights;
    private bool _factored;

    internal SplineCollocation(int count, int halfBand, bool rational = false)
    {
        var stride = 2L * halfBand + 1;
        if (stride * count > Array.MaxLength)
            throw new ArgumentException("The interpolation system would exceed the supported array size.");
        _halfBand = halfBand;
        _stride = (int)stride;
        _coefficients = new double[count * _stride];
        _values = new Vector3d[count];
        _weights = rational ? new double[count] : [];
    }

    internal void Set(int row, int column, double coefficient)
    {
        // The support at a sample can touch a column outside the band with an exactly zero coefficient.
        if (coefficient == 0)
            return;
        if (Math.Abs(column - row) > _halfBand || !double.IsFinite(coefficient))
            throw new ArithmeticException("An interpolation coefficient is invalid or outside the collocation band.");
        Coefficient(row, column) = coefficient;
    }

    internal void SetValue(int row, Vector3d value, double weight = 0)
    {
        _values[row] = value;
        if (_weights.Length != 0)
            _weights[row] = weight;
    }

    internal ReadOnlySpan<double> Weights => _weights;

    internal Point3d[] Solve()
    {
        var points = new Point3d[_values.Length];
        Solve(points);
        return points;
    }

    private void Factor()
    {
        var length = _values.Length;
        for (var pivot = 0; pivot < length; pivot++)
        {
            var diagonal = Coefficient(pivot, pivot);
            if (!(Math.Abs(diagonal) >= 1e-9 && double.IsFinite(diagonal)))
                throw new SplineSolveException(GordonFitFailure.Singular, "The interpolation system is numerically singular.");
            var last = Math.Min(length - 1, pivot + _halfBand);
            for (var row = pivot + 1; row <= last; row++)
            {
                var factor = Coefficient(row, pivot) / diagonal;
                Coefficient(row, pivot) = factor;
                if (factor == 0)
                    continue;
                for (var column = pivot + 1; column <= last; column++)
                    Coefficient(row, column) -= factor * Coefficient(pivot, column);
            }
        }
        _factored = true;
    }

    // A rectangular surface grid reuses the same factorization for every line of samples.
    internal void Solve(Span<Point3d> points)
    {
        SolveValues();
        for (var row = 0; row < _values.Length; row++)
        {
            var weight = _weights.Length == 0 ? 1 : _weights[row];
            if (!(weight > 0 && double.IsFinite(weight)))
                throw new ArithmeticException("The interpolated control weights must be positive and finite.");
            var cartesian = _values[row].Divide(weight);
            if (!cartesian.IsFinite)
                throw new SplineSolveException(GordonFitFailure.Numerical, "The interpolating controls exceed the finite coordinate range.");
            points[row] = cartesian.AsPoint();
        }
    }

    // A temporary homogeneous interpolant can supply a derivative before its weights are projected.
    internal void SolveHomogeneous(Span<Vector3d> numerators, Span<double> weights)
    {
        SolveValues();
        _values.AsSpan().CopyTo(numerators);
        _weights.AsSpan().CopyTo(weights);
    }

    internal void SolveHomogeneous(Span<HomogeneousPoint3d> controls)
    {
        SolveValues();
        for (var i = 0; i < _values.Length; i++)
            controls[i] = new(_values[i], _weights[i]);
    }

    internal void SolveScalars(Span<double> controls)
    {
        SolveValues();
        for (var i = 0; i < _values.Length; i++)
            controls[i] = _values[i].X;
    }

    private void SolveValues()
    {
        if (!_factored)
            Factor();
        var length = _values.Length;
        var rational = _weights.Length != 0;
        for (var pivot = 0; pivot < length; pivot++)
        {
            var last = Math.Min(length - 1, pivot + _halfBand);
            for (var row = pivot + 1; row <= last; row++)
            {
                var factor = Coefficient(row, pivot);
                if (factor == 0)
                    continue;
                _values[row] = _values[row].Subtract(_values[pivot].Scale(factor));
                if (rational)
                    _weights[row] -= factor * _weights[pivot];
            }
        }
        for (var row = length - 1; row >= 0; row--)
        {
            var point = _values[row];
            var weight = rational ? _weights[row] : 1;
            var last = Math.Min(length - 1, row + _halfBand);
            for (var column = row + 1; column <= last; column++)
            {
                point = point.Subtract(_values[column].Scale(Coefficient(row, column)));
                if (rational)
                    weight -= _weights[column] * Coefficient(row, column);
            }
            var diagonal = Coefficient(row, row);
            _values[row] = point.Divide(diagonal);
            if (rational)
                _weights[row] = weight / diagonal;
        }
    }

    private ref double Coefficient(int row, int column) =>
        ref _coefficients[row * _stride + (column - row + _halfBand)];
}
