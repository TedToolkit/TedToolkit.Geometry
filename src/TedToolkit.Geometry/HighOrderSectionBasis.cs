// Adapts gn_form in SolidCore's blend/fillet_section/form.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;

namespace TedToolkit.Geometry;

internal sealed class HighOrderSectionBasis
{
    internal Interval[][] First { get; }
    internal Interval[][] Second { get; }
    internal Interval[] Weights { get; }

    internal HighOrderSectionBasis(int order, double thumbweight)
    {
        // Clear both reparameterization denominators. The inputs are Taylor
        // coefficients, with the factorials already divided out.
        var difference = 1 - (Interval)thumbweight;
        var scale = Math.Max(1, difference.Magnitude);
        (First, Second) = ReadPair<Interval>(order, difference / scale, (Interval)1 / scale, (Interval)(-1) / scale, 1,
            static (a, b) => RoundedBernstein.Product(a, b));
        Weights = new Interval[First[0].Length];
        for (var i = 0; i < Weights.Length; i++)
            Weights[i] = First[0][i] + Second[0][i];
    }

    internal static void ReadVarying(IntervalTaylor weight, ReadOnlySpan<IntervalTaylorVector> railA,
        ReadOnlySpan<IntervalTaylorVector> railB, Span<HomogeneousTaylorControl> section)
    {
        var order = railA.Length - 1;
        IntervalTaylor one = (Interval)1;
        var (first, second) = ReadPair<IntervalTaylor>(order, one - weight, one, (Interval)(-1), one, Product);
        var normalization = first[0][0] + second[0][0];
        for (var i = 0; i < section.Length; i++)
        {
            IntervalTaylorVector numerator = default;
            for (var k = 0; k <= order; k++)
                numerator += railA[k] * first[k][i] + railB[k] * second[k][i];
            section[i] = new(numerator / normalization, (first[0][i] + second[0][i]) / normalization);
        }
    }

    private static (T[][] First, T[][] Second) ReadPair<T>(int order, T difference, T unit, T step, T one,
        Func<T[], T[], T[]> multiply) where T : struct
    {
        T[] da = [difference, unit];
        T[] db = [unit, difference];
        var first = new T[order + 2];
        var second = new T[order + 2];
        first[0] = second[^1] = one;
        return (ReadBasis(first, db, da, [default, step]), ReadBasis(second, da, db, [step, default]));

        T[][] ReadBasis(T[] blend, T[] opposite, T[] denominator, T[] increment)
        {
            var rail = multiply(blend, Power(opposite, order));
            var result = new T[order + 1][];
            T[] stepPower = [one];
            for (var k = 0; k <= order; k++)
            {
                result[k] = multiply(rail, multiply(Power(denominator, order - k), stepPower));
                if (k < order)
                    stepPower = multiply(stepPower, increment);
            }
            return result;
        }

        T[] Power(T[] factor, int exponent)
        {
            T[] product = [one];
            for (var i = 0; i < exponent; i++)
                product = multiply(product, factor);
            return product;
        }
    }

    private static IntervalTaylor[] Product(IntervalTaylor[] left, IntervalTaylor[] right)
    {
        var m = left.Length - 1;
        var n = right.Length - 1;
        var values = new IntervalTaylor[m + n + 1];
        Span<Interval> ratios = stackalloc Interval[left.Length];
        for (var k = 0; k < values.Length; k++)
        {
            var first = RoundedBernstein.FillProductWeights(m, n, k, ratios, out var count);
            for (var i = 0; i < count; i++)
                values[k] += left[first + i] * right[k - first - i] * ratios[i];
        }
        return values;
    }
}
