// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Monotone in SolidCore's geom/spline_space.rs.

namespace TedToolkit.Geometry;

/// <summary>A monotone piecewise cubic Hermite interpolation with optional end slope factors.</summary>
public sealed class MonotoneCubicInterpolation
{
    /// <summary>The maximum supported slope factor at an endpoint.</summary>
    public const double MaximumEndFactor = 3;

    private readonly double[] _x;
    private readonly double[] _y;
    private readonly double[] _slopes;
    private readonly double _startFactor;
    private readonly double _endFactor;

    /// <summary>Interpolates strictly increasing samples with harmonic-mean interior slopes.</summary>
    /// <param name="parameters">Two or more finite, strictly increasing parameters.</param>
    /// <param name="values">One finite, strictly increasing value per parameter.</param>
    /// <param name="startFactor">The factor applied to the start secant slope, in (0, 3].</param>
    /// <param name="endFactor">The factor applied to the end secant slope, in (0, 3].</param>
    /// <exception cref="ArgumentException">The samples or end factors are invalid.</exception>
    /// <exception cref="ArithmeticException">A span or slope exceeds the finite range.</exception>
    public MonotoneCubicInterpolation(ReadOnlySpan<double> parameters, ReadOnlySpan<double> values,
        double startFactor = 1, double endFactor = 1)
    {
        if (!(startFactor > 0 && startFactor <= MaximumEndFactor))
            throw new ArgumentOutOfRangeException(nameof(startFactor));
        if (!(endFactor > 0 && endFactor <= MaximumEndFactor))
            throw new ArgumentOutOfRangeException(nameof(endFactor));
        if (parameters.Length < 2 || parameters.Length != values.Length)
            throw new ArgumentException("Provide two or more parameter-value pairs.", nameof(values));
        _x = parameters.ToArray();
        _y = values.ToArray();
        _slopes = new double[parameters.Length];
        var previousWidth = 0d;
        var previousSecant = 0d;
        for (var i = 1; i < parameters.Length; i++)
        {
            if (!double.IsFinite(_x[i - 1]) || !double.IsFinite(_x[i]) || !(_x[i - 1] < _x[i]))
                throw new ArgumentException("Parameters must be finite and strictly increasing.", nameof(parameters));
            if (!double.IsFinite(_y[i - 1]) || !double.IsFinite(_y[i]) || !(_y[i - 1] < _y[i]))
                throw new ArgumentException("Values must be finite and strictly increasing.", nameof(values));
            var width = _x[i] - _x[i - 1];
            var secant = (_y[i] - _y[i - 1]) / width;
            if (!double.IsFinite(width) || !double.IsFinite(secant))
                throw new ArithmeticException("An interpolation secant exceeds the finite range.");
            var firstWeight = 2 * width + previousWidth;
            var secondWeight = width + 2 * previousWidth;
            var slope = i == 1 ? secant : (firstWeight + secondWeight) / (firstWeight / previousSecant + secondWeight / secant);
            if (!double.IsFinite(slope))
                throw new ArithmeticException("An interpolation slope exceeds the finite range.");
            _slopes[i - 1] = slope;
            previousWidth = width;
            previousSecant = secant;
        }
        _slopes[^1] = previousSecant;
        var startSlope = startFactor * _slopes[0];
        var endSlope = endFactor * _slopes[^1];
        if (!double.IsFinite(startSlope) || !double.IsFinite(endSlope))
            throw new ArithmeticException("An endpoint slope exceeds the finite range.");

        if (parameters.Length == 2)
        {
            _slopes[0] = startSlope;
            _slopes[^1] = endSlope;
            (_startFactor, _endFactor) = (1, 1);
        }
        else
            (_startFactor, _endFactor) = (startFactor, endFactor);
    }

    /// <summary>Gets the closed parameter domain.</summary>
    public (double Start, double End) Domain => (_x[0], _x[^1]);

    /// <summary>Evaluates the value and its first two derivatives at a parameter clamped to the domain.</summary>
    /// <remarks>An interior sample uses the piece on its right. NaN propagates into all three results.</remarks>
    public (double Value, double FirstDerivative, double SecondDerivative) Evaluate(double parameter)
    {
        var t = Math.Clamp(parameter, _x[0], _x[^1]);
        var index = Array.BinarySearch(_x, t);
        index = Math.Clamp(index >= 0 ? index : ~index - 1, 0, _x.Length - 2);
        var width = _x[index + 1] - _x[index];
        var s = (t - _x[index]) / width;
        var first = 1d;
        var second = 0d;
        if (index == 0 && _startFactor != 1)
            (s, first, second) = ChangeSpeed(_startFactor, s);
        else if (index == _x.Length - 2 && _endFactor != 1)
        {
            var (reverse, rate, acceleration) = ChangeSpeed(_endFactor, 1 - s);
            (s, first, second) = (1 - reverse, rate, -acceleration);
        }

        var y0 = _y[index];
        var y1 = _y[index + 1];
        var m0 = _slopes[index];
        var m1 = _slopes[index + 1];
        var s2 = s * s;
        var s3 = s2 * s;
        var value = (2 * s3 - 3 * s2 + 1) * y0 + (s3 - 2 * s2 + s) * width * m0 +
            (-2 * s3 + 3 * s2) * y1 + (s3 - s2) * width * m1;
        var d1 = ((6 * s2 - 6 * s) * y0 + (3 * s2 - 4 * s + 1) * width * m0 +
            (-6 * s2 + 6 * s) * y1 + (3 * s2 - 2 * s) * width * m1) / width;
        var d2 = ((12 * s - 6) * y0 + (6 * s - 4) * width * m0 +
            (-12 * s + 6) * y1 + (6 * s - 2) * width * m1) / (width * width);
        return first == 1 && second == 0 ? (value, d1, d2) : (value, d1 * first, d2 * first * first + d1 * second / width);
    }

    private static (double Position, double Rate, double Acceleration) ChangeSpeed(double factor, double parameter)
    {
        // The quartic speed map matches the first two derivatives at the inner join.
        // Keeping the factor separate preserves a tiny nonzero endpoint slope.
        var r = 1 - parameter;
        var cube = r * r * r;
        var g = r * r * (1 - 4 * parameter);
        return (factor * parameter * cube + parameter * (1 - cube), factor * g + (1 - g),
            (factor - 1) * r * (12 * parameter - 6));
    }
}
