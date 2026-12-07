// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts local_basis in SolidCore's eval/plan/basis.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    /// <summary>Evaluates one B-spline basis function and its derivatives from its local support knots.</summary>
    /// <param name="localKnots">The finite nondecreasing support knots. A degree-p function takes p + 2 knots.</param>
    /// <param name="parameter">The finite evaluation parameter, which may lie outside the support.</param>
    /// <param name="derivatives">The destination from order zero onward. Orders above the degree are zero.</param>
    /// <param name="side">The one-sided limit at a knot, including the two support boundaries.</param>
    /// <exception cref="ArgumentException">The knots or buffer are invalid or overlap.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">A derivative or workspace exceeds the supported range.</exception>
    public static void EvaluateLocalBasisDerivatives(ReadOnlySpan<double> localKnots, double parameter,
        Span<double> derivatives, SplineKnotSide side = SplineKnotSide.Right)
    {
        if (localKnots.Length < 2)
            throw new ArgumentException("A local knot vector requires at least two knots.", nameof(localKnots));
        if (derivatives.IsEmpty || localKnots.Overlaps(derivatives))
            throw new ArgumentException("Provide a separate destination for the value and any derivatives.", nameof(derivatives));
        if (!double.IsFinite(parameter))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        for (var i = 0; i < localKnots.Length; i++)
            if (!double.IsFinite(localKnots[i]) || i > 0 && localKnots[i - 1] > localKnots[i])
                throw new ArgumentException("Local knots must be finite and nondecreasing.", nameof(localKnots));

        derivatives.Clear();
        var span = -1;
        for (var i = 0; i < localKnots.Length - 1; i++)
        {
            if (side == SplineKnotSide.Right ? localKnots[i] <= parameter && parameter < localKnots[i + 1]
                : localKnots[i] < parameter && parameter <= localKnots[i + 1])
            {
                span = i;
                break;
            }
        }
        if (span < 0)
            return;

        var degree = localKnots.Length - 2;
        var width = degree + 1;
        var order = Math.Min(degree, derivatives.Length - 1);
        var count = (long)width * (order + 1);
        if (count > Array.MaxLength)
            throw new ArithmeticException("The local basis workspace exceeds the supported array size.");
        Span<ScaledNumber> table = count <= 256 ? stackalloc ScaledNumber[(int)count] : new ScaledNumber[(int)count];
        table.Clear();
        table[span] = ScaledNumber.From(1);
        var u = ScaledNumber.From(parameter);
        var one = ScaledNumber.From(1);
        // Each column reads the still-unmodified column to its right from the preceding degree.
        // Descending derivative orders keep the lower-order rows from that same degree available.
        for (var current = 1; current <= degree; current++)
        {
            var p = ScaledNumber.From(current);
            for (var j = 0; j <= degree - current; j++)
            {
                var lower = ScaledNumber.From(localKnots[j]);
                var upper = ScaledNumber.From(localKnots[j + current + 1]);
                var leftWidth = ScaledNumber.From(localKnots[j + current]).Subtract(lower);
                var rightWidth = upper.Subtract(ScaledNumber.From(localKnots[j + 1]));
                var left = leftWidth.IsZero ? default : one.Divide(leftWidth);
                var right = rightWidth.IsZero ? default : one.Divide(rightWidth);
                for (var k = Math.Min(current, order); k >= 1; k--)
                {
                    var previous = (k - 1) * width + j;
                    table[k * width + j] = p.Multiply(table[previous].Multiply(left)
                        .Subtract(table[previous + 1].Multiply(right)));
                }
                table[j] = table[j].Multiply(u.Subtract(lower).Multiply(left))
                    .Add(table[j + 1].Multiply(upper.Subtract(u).Multiply(right)));
            }
        }
        for (var k = 0; k <= order; k++)
            derivatives[k] = SplineBasis.ToFiniteFunctionValue(table[k * width]);
    }
}
