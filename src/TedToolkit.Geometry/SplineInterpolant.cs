// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Interpolant, Lu, tensor_fit and contract in SolidCore's geom/spline_space.rs.

namespace TedToolkit.Geometry;

/// <summary>A prescribed value or derivative of a spline at a parameter.</summary>
/// <param name="Parameter">The condition's location.</param>
/// <param name="DerivativeOrder">Zero for a value or a positive derivative order.</param>
public readonly record struct SplineInterpolationCondition(double Parameter, int DerivativeOrder = 0);

/// <summary>A factored spline interpolation operator reusable with independent sets of control data.</summary>
public sealed class SplineInterpolant
{
    private readonly SplineInterpolationCondition[] _conditions;
    private readonly double[] _factors;
    private readonly int[] _pivots;

    /// <summary>Factors the equations in the supplied condition order.</summary>
    /// <exception cref="ArgumentException">The condition count, parameter, or derivative order is invalid.</exception>
    /// <exception cref="ArithmeticException">The equations are singular or a basis derivative exceeds the finite range.</exception>
    public SplineInterpolant(SplineSpace space, ReadOnlySpan<SplineInterpolationCondition> conditions)
    {
        ArgumentNullException.ThrowIfNull(space);
        Space = space;
        var count = space.ControlCount;
        if (conditions.Length != count)
            throw new ArgumentException("Supply one condition per basis function.", nameof(conditions));
        _conditions = conditions.ToArray();
        _factors = new double[count * count];
        _pivots = new int[count];
        Span<double> row = stackalloc double[space.Degree + 1];
        for (var i = 0; i < count; i++)
        {
            var first = space.EvaluateBasis(_conditions[i].Parameter, _conditions[i].DerivativeOrder, row);
            row.CopyTo(_factors.AsSpan(i * count + first));
        }
        Factor();
    }

    /// <summary>Gets the space of the solved spline.</summary>
    public SplineSpace Space { get; }

    /// <summary>Gets the condition order expected by each solve.</summary>
    public ReadOnlySpan<SplineInterpolationCondition> Conditions => _conditions;

    /// <summary>Uses a single polynomial for up to four conditions and an averaged-knot cubic for more.</summary>
    /// <remarks>A lone condition gains a slope condition at the same parameter. Supply a zero slope for a constant fit.</remarks>
    /// <exception cref="ArgumentException">The domain, condition count, or condition parameters are invalid.</exception>
    /// <exception cref="ArithmeticException">The conditions fail to determine a finite spline.</exception>
    public static SplineInterpolant Lowest(ReadOnlySpan<SplineInterpolationCondition> conditions, double start, double end)
    {
        if (conditions.IsEmpty || conditions.Length > SplineSpace.MaximumControlCount)
            throw new ArgumentException("Supply at least one condition within the dimension limit.", nameof(conditions));
        foreach (var condition in conditions)
            if (!double.IsFinite(condition.Parameter) || !(start <= condition.Parameter && condition.Parameter <= end))
                throw new ArgumentException("Every condition must be in the domain.", nameof(conditions));
        if (conditions.Length == 1)
            return new(SplineSpace.Polynomial(1, start, end), [conditions[0], new(conditions[0].Parameter, 1)]);
        if (conditions.Length <= 4)
            return new(SplineSpace.Polynomial(conditions.Length - 1, start, end), conditions);

        var parameters = new double[conditions.Length];
        for (var i = 0; i < parameters.Length; i++)
            parameters[i] = conditions[i].Parameter;
        Array.Sort(parameters);
        var breaks = new double[conditions.Length - 2];
        breaks[0] = start;
        for (var i = 1; i < breaks.Length - 1; i++)
            breaks[i] = (parameters[i] + parameters[i + 1] + parameters[i + 2]) / 3;
        breaks[^1] = end;
        return new(SplineSpace.WithBreaks(3, breaks), conditions);
    }

    /// <summary>Factors value conditions at the supplied breaks and appends the two domain-end slopes.</summary>
    /// <exception cref="ArgumentException">The number of breaks and slopes does not match the space dimension.</exception>
    /// <exception cref="ArithmeticException">The conditions fail to determine a finite spline.</exception>
    public static SplineInterpolant Complete(SplineSpace space, ReadOnlySpan<double> breaks)
    {
        ArgumentNullException.ThrowIfNull(space);
        if (breaks.Length != space.ControlCount - 2)
            throw new ArgumentException("The space requires one condition per break and two end slopes.", nameof(breaks));
        var conditions = new SplineInterpolationCondition[space.ControlCount];
        for (var i = 0; i < breaks.Length; i++)
            conditions[i] = new(breaks[i]);
        conditions[^2] = new(space.Domain.Start, 1);
        conditions[^1] = new(space.Domain.End, 1);
        return new(space, conditions);
    }

    /// <summary>Solves scalar control values for the supplied condition values.</summary>
    /// <exception cref="ArgumentException">The value count is incorrect.</exception>
    /// <exception cref="ArithmeticException">A condition value or solved control is nonfinite.</exception>
    public double[] Fit(ReadOnlySpan<double> values) => Solve(values, static (a, b, f) => a + b * f,
        static (value, factor) => value * factor, ValidateFinite);

    /// <summary>Solves four independent control components without projecting homogeneous coordinates.</summary>
    /// <exception cref="ArgumentException">The value count is incorrect.</exception>
    /// <exception cref="ArithmeticException">A condition value or solved control is nonfinite.</exception>
    public HomogeneousPoint3d[] Fit(ReadOnlySpan<HomogeneousPoint3d> values) => Solve(values, SplineSpace.AddScaled,
        static (value, factor) => new(value.Numerator.Scale(factor), value.Weight * factor), SplineSpace.ValidateFinite);

    /// <summary>Fits a tensor control net by solving along both spline axes.</summary>
    /// <param name="along">The operator for the first axis.</param>
    /// <param name="across">The operator for the second axis.</param>
    /// <param name="values">The rectangular condition grid with the second index changing fastest.</param>
    /// <returns>The flat control net with the second index changing fastest.</returns>
    /// <exception cref="ArgumentException">The condition grid has the wrong size.</exception>
    /// <exception cref="ArithmeticException">A condition value or solved control is nonfinite.</exception>
    public static HomogeneousPoint3d[] FitTensor(SplineInterpolant along, SplineInterpolant across,
        ReadOnlySpan<HomogeneousPoint3d> values)
    {
        ArgumentNullException.ThrowIfNull(along);
        ArgumentNullException.ThrowIfNull(across);
        var rows = along.Space.ControlCount;
        var columns = across.Space.ControlCount;
        if (values.Length != rows * columns)
            throw new ArgumentException("Supply one value per pair of conditions.", nameof(values));
        var output = new HomogeneousPoint3d[values.Length];
        var column = new HomogeneousPoint3d[rows];
        for (var j = 0; j < columns; j++)
        {
            for (var i = 0; i < rows; i++)
                column[i] = values[i * columns + j];
            var fitted = along.Fit(column);
            for (var i = 0; i < rows; i++)
                output[i * columns + j] = fitted[i];
        }
        for (var i = 0; i < rows; i++)
        {
            var row = output.AsSpan(i * columns, columns);
            across.Fit(row).AsSpan().CopyTo(row);
        }
        return output;
    }

    private T[] Solve<T>(ReadOnlySpan<T> data, Func<T, T, double, T> addScaled, Func<T, double, T> scale, Action<T> validate)
    {
        var count = _pivots.Length;
        if (data.Length != count)
            throw new ArgumentException("Supply one value per retained condition.", "values");
        foreach (var value in data)
            validate(value);
        var output = data.ToArray();
        for (var i = 0; i < count; i++)
            (output[i], output[_pivots[i]]) = (output[_pivots[i]], output[i]);
        for (var row = 0; row < count; row++)
        for (var column = 0; column < row; column++)
            output[row] = addScaled(output[row], output[column], -_factors[row * count + column]);
        for (var row = count - 1; row >= 0; row--)
        {
            for (var column = row + 1; column < count; column++)
                output[row] = addScaled(output[row], output[column], -_factors[row * count + column]);
            output[row] = scale(output[row], 1 / _factors[row * count + row]);
            validate(output[row]);
        }
        return output;
    }

    private void Factor()
    {
        var count = _pivots.Length;
        var scale = 0d;
        foreach (var value in _factors)
            scale = Math.Max(scale, Math.Abs(value));
        var minimum = scale * 1e-13;
        for (var k = 0; k < count; k++)
        {
            var pivot = k;
            var largest = Math.Abs(_factors[k * count + k]);
            for (var row = k + 1; row < count; row++)
            {
                var magnitude = Math.Abs(_factors[row * count + k]);
                if (magnitude > largest)
                    (pivot, largest) = (row, magnitude);
            }
            if (!(largest > minimum) || !double.IsFinite(largest))
                throw new ArithmeticException("The spline interpolation conditions are singular.");
            _pivots[k] = pivot;
            if (pivot != k)
                DenseMatrix.SwapCoefficients(_factors.AsSpan(k * count, count), _factors.AsSpan(pivot * count, count));
            var diagonal = _factors[k * count + k];
            for (var row = k + 1; row < count; row++)
            {
                var factor = _factors[row * count + k] / diagonal;
                _factors[row * count + k] = factor;
                if (factor == 0)
                    continue;
                for (var column = k + 1; column < count; column++)
                    _factors[row * count + column] -= factor * _factors[k * count + column];
            }
        }
    }

    private static void ValidateFinite(double value)
    {
        if (!double.IsFinite(value))
            throw new ArithmeticException("A spline coefficient exceeds the finite range.");
    }
}
