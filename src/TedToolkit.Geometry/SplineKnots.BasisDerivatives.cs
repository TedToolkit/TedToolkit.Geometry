// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the active-basis derivative layouts in SolidCore's basis_basic.rs and basis_adv.rs.

namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    /// <summary>Evaluates the active basis functions and their derivatives at a parameter.</summary>
    /// <param name="knots">The finite expanded knot vector, which can have unclamped ends and full breaks.</param>
    /// <param name="degree">The nonnegative basis degree.</param>
    /// <param name="parameter">A parameter in the closed active domain.</param>
    /// <param name="derivatives">Consecutive rows of degree plus one values, starting with order zero.
    /// Supply at least one row. Orders above the degree are zero.</param>
    /// <param name="side">The parameter limit to take at an interior knot.</param>
    /// <returns>The global index of the first basis function in each row.</returns>
    /// <exception cref="ArgumentException">The knots, parameter, side or buffer are invalid, or the buffer overlaps the knots.</exception>
    /// <exception cref="ArithmeticException">A requested derivative exceeds double precision's finite range.</exception>
    public static int EvaluateBasisDerivatives(ReadOnlySpan<double> knots, int degree, double parameter,
        Span<double> derivatives, SplineKnotSide side = SplineKnotSide.Right)
    {
        var controlCount = ValidateBasisKnots(knots, degree, side);
        var width = degree + 1;
        if (derivatives.Length < width || derivatives.Length % width != 0 || knots.Overlaps(derivatives))
            throw new ArgumentException("Provide one or more full derivative rows in a separate buffer.", nameof(derivatives));
        var workLength = Math.Min(width, derivatives.Length / width) * width;
        Span<ScaledNumber> workspace = workLength <= 256 ? stackalloc ScaledNumber[workLength] : new ScaledNumber[workLength];
        return WriteBasisDerivatives(knots, degree, controlCount, parameter, side, workspace, derivatives);
    }

    /// <summary>Evaluates active basis derivatives at a set of parameters in the supplied order.</summary>
    /// <param name="knots">The finite expanded knot vector, which can have unclamped ends and full breaks.</param>
    /// <param name="degree">The nonnegative basis degree.</param>
    /// <param name="parameters">Parameters in the closed active domain. Repetitions are allowed.</param>
    /// <param name="order">The highest derivative order to write, including zero.</param>
    /// <param name="firstIndices">A destination of one first active basis index per parameter.</param>
    /// <param name="derivatives">A separate destination of (order + 1) × (degree + 1) values per parameter,
    /// ordered by increasing derivative order within each parameter. Orders above the degree are zero.</param>
    /// <param name="side">The parameter limit to take at interior knots.</param>
    /// <exception cref="ArgumentException">The knots, parameters, side, order or destinations are invalid.</exception>
    /// <exception cref="ArithmeticException">A requested derivative exceeds double precision's finite range.</exception>
    public static void EvaluateBasisDerivatives(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<double> parameters,
        int order, Span<int> firstIndices, Span<double> derivatives, SplineKnotSide side = SplineKnotSide.Right)
    {
        var controlCount = ValidateBasisKnots(knots, degree, side);
        ArgumentOutOfRangeException.ThrowIfNegative(order);
        var width = degree + 1;
        var sampleSize = (order + 1L) * width;
        if (firstIndices.Length != parameters.Length)
            throw new ArgumentException("Provide one first index per parameter.", nameof(firstIndices));
        if (parameters.IsEmpty && derivatives.IsEmpty)
            return;
        if (sampleSize > derivatives.Length || derivatives.Length % sampleSize != 0 ||
            derivatives.Length / sampleSize != parameters.Length || knots.Overlaps(derivatives) || parameters.Overlaps(derivatives))
            throw new ArgumentException("Provide a separate buffer with a complete set of derivative rows per parameter.", nameof(derivatives));

        var workLength = (Math.Min(order, degree) + 1) * width;
        Span<ScaledNumber> workspace = workLength <= 256 ? stackalloc ScaledNumber[workLength] : new ScaledNumber[workLength];
        for (var i = 0; i < parameters.Length; i++)
            firstIndices[i] = WriteBasisDerivatives(knots, degree, controlCount, parameters[i], side, workspace,
                derivatives.Slice(i * (int)sampleSize, (int)sampleSize));
    }

    private static int ValidateBasisKnots(ReadOnlySpan<double> knots, int degree, SplineKnotSide side)
    {
        if (side is not SplineKnotSide.Left and not SplineKnotSide.Right)
            throw new ArgumentOutOfRangeException(nameof(side));
        return ValidateExpandedKnots(knots, degree, nameof(knots), requireClamped: false);
    }

    internal static int WriteBasisDerivatives(ReadOnlySpan<double> knots, int degree, int controlCount, double parameter,
        SplineKnotSide side, Span<ScaledNumber> workspace, Span<double> derivatives)
    {
        if (!(parameter >= knots[degree] && parameter <= knots[controlCount]))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        var span = SplineBasis.FindSpan(knots, degree, parameter, side);
        var width = degree + 1;
        var rowCount = workspace.Length / width;
        SplineBasis.EvaluateTaylor(knots, degree, span, parameter, rowCount - 1, workspace);

        var factorial = ScaledNumber.From(1);
        for (var order = 0; order < rowCount; order++)
        {
            if (order > 1)
                factorial = factorial.Multiply(ScaledNumber.From(order));
            var offset = order * width;
            for (var j = offset; j < offset + width; j++)
            {
                var value = workspace[j].Multiply(factorial).ToDouble();
                if (!double.IsFinite(value))
                    throw new ArithmeticException("The basis derivative exceeds the finite double range.");
                derivatives[j] = value;
            }
        }
        derivatives[workspace.Length..].Clear();
        return span - degree;
    }
}
