namespace TedToolkit.Geometry;

internal static class RoundedBernstein
{
    internal static RoundedInterval[][] ComposeBasis(ReadOnlySpan<RoundedInterval> parameter,
        ReadOnlySpan<RoundedInterval> complement, int degree)
    {
        RoundedInterval[][] previous = [[1]];
        for (var order = 1; order <= degree; order++)
        {
            var next = new RoundedInterval[order + 1][];
            for (var i = 0; i <= order; i++)
            {
                var row = i == 0 ? new RoundedInterval[(parameter.Length - 1) * order + 1] :
                    Product(previous[i - 1], parameter);
                if (i < order)
                {
                    var second = Product(previous[i], complement);
                    for (var j = 0; j < row.Length; j++)
                        row[j] += second[j];
                }
                next[i] = row;
            }
            previous = next;
        }
        return previous;
    }

    internal static RoundedInterval[] Product(ReadOnlySpan<RoundedInterval> left, ReadOnlySpan<RoundedInterval> right)
    {
        var m = left.Length - 1;
        var n = right.Length - 1;
        var values = new RoundedInterval[m + n + 1];
        if (m + n > 56)
        {
            EncloseHighDegreeProduct(left, right, values);
            return values;
        }
        for (var i = 0; i <= m; i++)
        for (var j = 0; j <= n; j++)
        {
            var ratio = (RoundedInterval)Binomial(m, i) * Binomial(n, j) / Binomial(m + n, i + j);
            values[i + j] += ratio * left[i] * right[j];
        }
        return values;
    }

    internal static long Binomial(int n, int k)
    {
        var value = 1L;
        for (var i = 1; i <= Math.Min(k, n - k); i++)
            value = value * (n - i + 1) / i;
        return value;
    }

    internal static int FillProductWeights(int m, int n, int k, Span<RoundedInterval> weights, out int count)
    {
        var first = Math.Max(0, k - n);
        var last = Math.Min(m, k);
        count = last - first + 1;
        if (m + n <= 56)
        {
            var denominator = Binomial(m + n, k);
            for (var j = first; j <= last; j++)
                weights[j - first] = (RoundedInterval)Binomial(m, j) * Binomial(n, k - j) / denominator;
            return first;
        }

        var sum = FillRelativeWeights(m, n, k, weights, first, last);
        for (var j = 0; j < count; j++)
            weights[j] /= sum;
        return first;
    }

    private static void EncloseHighDegreeProduct(ReadOnlySpan<RoundedInterval> left, ReadOnlySpan<RoundedInterval> right,
        Span<RoundedInterval> product)
    {
        var m = left.Length - 1;
        var n = right.Length - 1;
        var count = Math.Min(m, n) + 1;
        Span<RoundedInterval> weights = count <= 64 ? stackalloc RoundedInterval[count] : new RoundedInterval[count];
        for (var k = 0; k < product.Length; k++)
        {
            var first = Math.Max(0, k - n);
            var last = Math.Min(m, k);
            var sum = FillRelativeWeights(m, n, k, weights, first, last);
            RoundedInterval coefficient = default;
            for (var j = first; j <= last; j++)
                coefficient += weights[j - first] * left[j] * right[k - j];
            product[k] = coefficient / sum;
        }
    }

    private static RoundedInterval FillRelativeWeights(int m, int n, int k, Span<RoundedInterval> weights, int first, int last)
    {
        var mode = Math.Clamp((int)((k + 1d) * (m + 1d) / (m + n + 2d)), first, last);
        weights[mode - first] = 1;
        RoundedInterval sum = 1;
        // Enclose the coefficients relative to their largest term before
        // normalizing, so no individual binomial can overflow.
        for (var j = mode; j < last; j++)
        {
            var next = weights[j - first] * ((RoundedInterval)(m - j) / (j + 1d)) *
                ((RoundedInterval)(k - j) / (n - k + j + 1d));
            weights[j + 1 - first] = next;
            sum += next;
        }
        for (var j = mode; j > first; j--)
        {
            var next = weights[j - first] * ((RoundedInterval)j / (m - j + 1d)) *
                ((RoundedInterval)(n - k + j) / (k - j + 1d));
            weights[j - 1 - first] = next;
            sum += next;
        }
        return sum;
    }
}
