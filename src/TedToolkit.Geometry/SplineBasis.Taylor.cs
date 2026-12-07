namespace TedToolkit.Geometry;

internal static partial class SplineBasis
{
    internal static int FindFunctionSpan(ReadOnlySpan<double> knots, int degree, double parameter, SplineKnotSide side, string argument)
    {
        if (!(knots[0] <= parameter && parameter <= knots[^1]))
            throw new ArgumentOutOfRangeException(argument);
        if (side is not SplineKnotSide.Left and not SplineKnotSide.Right)
            throw new ArgumentOutOfRangeException(nameof(side));

        // Outside the active domain, continue the first or last nonempty polynomial span.
        var locator = Math.Clamp(parameter, knots[degree], knots[knots.Length - degree - 1]);
        return FindSpan(knots, degree, locator, side);
    }

    internal static ScaledNumber EvaluateLinearCombination(ReadOnlySpan<double> coefficients, ReadOnlySpan<ScaledNumber> basis)
    {
        var sum = default(ScaledNumber);
        for (var i = 0; i < basis.Length; i++)
            sum = sum.Add(ScaledNumber.From(coefficients[i]).Multiply(basis[i]));
        return sum;
    }

    internal static void ValidateFunctionCoefficients(ReadOnlySpan<double> coefficients, long count)
    {
        if (coefficients.Length != count)
            throw new ArgumentException("Provide one coefficient per basis function.", nameof(coefficients));
        foreach (var value in coefficients)
            if (!double.IsFinite(value))
                throw new ArgumentException("Every coefficient must be finite.", nameof(coefficients));
    }

    internal static double ToFiniteFunctionValue(ScaledNumber value)
    {
        var result = value.ToDouble();
        if (!double.IsFinite(result))
            throw new ArithmeticException("The scalar spline result exceeds the finite double range.");
        return result;
    }

    // Expands all active basis functions around the parameter, storing order k
    // divided by k! in row k. Ascending degrees use the two affine knot factors.
    internal static void EvaluateTaylor(ReadOnlySpan<double> knots, int degree, int span, double parameter,
        int order, Span<ScaledNumber> coefficients)
    {
        var stride = degree + 1;
        coefficients.Clear();
        var one = ScaledNumber.From(1);
        coefficients[0] = one;
        for (var current = 1; current <= degree; current++)
        {
            for (var i = current; i >= 0; i--)
            {
                var knot = span - current + i;
                var leftStep = default(ScaledNumber);
                var rightStep = default(ScaledNumber);
                var left = default(ScaledNumber);
                var right = default(ScaledNumber);
                if (i != 0)
                {
                    leftStep = one.Divide(ScaledNumber.From(knots[knot + current] - knots[knot]));
                    left = ScaledNumber.From(parameter - knots[knot]).Multiply(leftStep);
                }
                if (i != current)
                {
                    rightStep = one.Divide(ScaledNumber.From(knots[knot + current + 1] - knots[knot + 1]));
                    right = ScaledNumber.From(knots[knot + current + 1] - parameter).Multiply(rightStep);
                }

                for (var k = Math.Min(order, current); k >= 0; k--)
                {
                    var index = k * stride + i;
                    var result = coefficients[index].Multiply(right);
                    if (i != 0)
                        result = result.Add(coefficients[index - 1].Multiply(left));
                    if (k != 0)
                    {
                        result = result.Subtract(coefficients[index - stride].Multiply(rightStep));
                        if (i != 0)
                            result = result.Add(coefficients[index - stride - 1].Multiply(leftStep));
                    }
                    coefficients[index] = result;
                }
            }
        }
    }
}
