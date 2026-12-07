namespace TedToolkit.Geometry;

internal static class BernsteinPolynomial
{
    internal static double[] Multiply(ReadOnlySpan<double> first, ReadOnlySpan<double> second)
    {
        var m = first.Length - 1;
        var n = second.Length - 1;
        var result = new double[checked(m + n + 1)];
        if (m + n <= 56)
        {
            for (var i = 0; i <= m; i++)
            for (var j = 0; j <= n; j++)
            {
                var factor = (double)RoundedBernstein.Binomial(m, i) * RoundedBernstein.Binomial(n, j) /
                    RoundedBernstein.Binomial(m + n, i + j);
                result[i + j] += factor * first[i] * second[j];
            }
            return result;
        }

        var factors = new RoundedInterval[Math.Min(m, n) + 1];
        for (var k = 0; k < result.Length; k++)
        {
            var start = RoundedBernstein.FillProductWeights(m, n, k, factors, out var count);
            for (var j = 0; j < count; j++)
            {
                var i = start + j;
                var factor = double.Lerp(factors[j].Low, factors[j].High, .5);
                result[k] += factor * first[i] * second[k - i];
            }
        }
        return result;
    }

    internal static double[] Elevate(ReadOnlySpan<double> coefficients, int degree)
    {
        var elevated = coefficients.ToArray();
        for (var d = coefficients.Length; d <= degree; d++)
        {
            var next = new double[d + 1];
            next[0] = elevated[0];
            next[^1] = elevated[^1];
            for (var i = 1; i < d; i++)
            {
                var alpha = (double)i / d;
                next[i] = alpha * elevated[i - 1] + (1 - alpha) * elevated[i];
            }
            elevated = next;
        }
        return elevated;
    }

    internal static double[] UnitKnots(int controlCount)
    {
        var knots = new double[checked(2 * controlCount)];
        knots.AsSpan(controlCount).Fill(1);
        return knots;
    }
}
