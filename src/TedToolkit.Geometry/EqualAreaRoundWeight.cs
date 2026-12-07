// Adapts gn_half_angle, gn_target, gn_area_sum and gn_invert in SolidCore's blend/fillet_section/tay.rs. See NOTICE.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Vector = TedToolkit.Geometry.PlanarBlendSpine.EnclosedVector;

namespace TedToolkit.Geometry;

internal sealed class EqualAreaRoundWeight(int order)
{
    private const int AreaIntervals = 2048;
    private const int CellsPerUnit = 128;
    private static readonly Interval[] Sinc = MakeAngleCoefficients(numerator: false);
    private static readonly Interval[] SineMinusAngleCosine = MakeAngleCoefficients(numerator: true);
    private readonly AreaNode[] _nodes = ReadAreaNodes(order);
    private readonly Dictionary<int, IntervalTaylor> _cells = new();

    internal bool TryRead(IntervalTaylor cosine, int stationOrder, out IntervalTaylor result, bool tightenDerivatives = false)
    {
        result = default;
        var x = cosine[0];
        if (!(x.Low > -1 && x.High < 1))
            return false;
        IntervalTaylor one = (Interval)1;
        var sinSquared = one - cosine.Square();
        if (!(sinSquared[0].Low > 0))
            return false;
        var slope = cosine.Derivative() / (sinSquared.Sqrt() * 2);
        IntervalTaylor angle = Interval.Outward(Math.Acos(x.High) * .5, Math.Acos(x.Low) * .5);
        for (var i = 1; i <= stationOrder; i++)
            angle[i] = (0 - slope[i - 1]) / i;
        var squared = angle.Square();
        var sinc = ComposeAngleSeries(Sinc, squared, stationOrder);
        var target = ComposeAngleSeries(SineMinusAngleCosine, squared, stationOrder) / (sinc * sinc * sinc);
        // The target increases with the half angle. Use its endpoints for the constant
        // term so that the numerator and denominator do not widen it independently.
        target[0] = new(TargetAt(squared[0].Low).Low, TargetAt(squared[0].High).High);
        if (!TryEncloseRoot(cosine[0], target[0], stationOrder, tightenDerivatives, out var root, out var area))
            return false;

        // I(w(s)) = target(s). The new coefficient enters through I'(w0).
        IntervalTaylor increment = default;
        for (var i = 1; i <= stationOrder; i++)
        {
            Interval correction = default;
            var power = increment;
            for (var j = 2; j <= i; j++)
            {
                power *= increment;
                correction += area[j] * power[i];
            }
            increment[i] = (target[i] - correction) / area[1];
        }
        increment[0] = root;
        result = increment;
        return true;
    }

    private bool TryEncloseRoot(Interval cosine, Interval target, int stationOrder, bool tightenDerivatives, out Interval root,
        out IntervalTaylor derivatives)
    {
        root = default;
        derivatives = default;
        double guess;
        try
        {
            guess = ExactRoundBuilder.GetEqualAreaThumbweight(order, Math.PI - Math.Acos(Vector.Middle(cosine)));
        }
        catch (ArgumentOutOfRangeException)
        {
            return false;
        }
        var atGuess = ReadArea(guess, 1);
        var residual = atGuess[0] - target;
        if (!(atGuess[1].High < 0 && double.IsFinite(residual.Magnitude)))
            return false;
        var width = Math.Max(1e-12 * (1 + Math.Abs(guess)), 2 * (residual / atGuess[1]).Magnitude);
        for (var attempt = 0; attempt < 8; attempt++, width *= 2)
        {
            var box = Interval.Outward(guess - width, guess + width);
            if (!(box.High < 1 && double.IsFinite(box.Low)))
                return false;
            var area = stationOrder <= 1 || tightenDerivatives ? ReadArea(box, 1) : ReadCachedArea(box);
            if (!(area[1].High < 0) && width < 1d / CellsPerUnit)
                area = ReadArea(box, 4);
            if (!(area[1].High < 0))
                continue;
            var image = guess - residual / area[1];
            if (!(image.Low > box.Low && image.High < box.High))
                continue;
            root = image;
            if (stationOrder == 0)
                return true;
            // Point jets and Hermite endpoint rows need tight derivatives at the root.
            // Coarser cached cells suffice for bounds on a span's remainder.
            derivatives = tightenDerivatives || stationOrder == 1 ? ReadArea(root, stationOrder) : ReadCachedArea(root);
            if (!(derivatives[1].High < 0))
                derivatives = ReadArea(root, 4);
            return derivatives[1].High < 0;
        }
        return false;
    }

    private IntervalTaylor ReadCachedArea(Interval weight)
    {
        var low = Math.Floor(weight.Low * CellsPerUnit);
        var high = Math.Floor(weight.High * CellsPerUnit);
        if (low <= int.MinValue || high >= CellsPerUnit - 1 || high - low > 32)
            return ReadArea(weight, 4);
        IntervalTaylor result = default;
        for (var i = (int)low; i <= (int)high; i++)
        {
            if (!_cells.TryGetValue(i, out var cell))
            {
                cell = ReadArea(new((double)i / CellsPerUnit, (i + 1d) / CellsPerUnit), 4);
                _cells.Add(i, cell);
            }
            for (var k = 0; k <= 4; k++)
                result[k] = i == low ? cell[k] : result[k].Hull(cell[k]);
        }
        return result;
    }

    private IntervalTaylor ReadArea(Interval weight, int derivativeOrder)
    {
        var v = 1 - weight;
        var v2 = v.Square();
        IntervalTaylor sum = default;
        Span<Interval> denominator = stackalloc Interval[5];
        Span<Interval> numerator = stackalloc Interval[5];
        Span<Interval> quotient = stackalloc Interval[5];
        foreach (var node in _nodes)
        {
            // With z = t(1-t), d1*d2 = z + (1-2z)v + z*v².
            // The area numerator is v² times a positive quadratic in v.
            var z = node.Product;
            var d0 = z * (1 + v2) + node.Linear * v;
            denominator[0] = d0.Square();
            numerator[0] = v2 * (node.Second + v * (node.Third + v * node.Fourth));
            if (derivativeOrder > 0)
            {
                var d1 = 0 - (node.Linear + 2 * z * v);
                denominator[1] = 2 * d0 * d1;
                numerator[1] = (0 - v) * (2 * node.Second + v * (3 * node.Third + 4 * v * node.Fourth));
                denominator[2] = d1.Square() + 2 * d0 * z;
                denominator[3] = 2 * d1 * z;
                denominator[4] = z.Square();
                numerator[2] = node.Second + v * (3 * node.Third + 6 * v * node.Fourth);
                numerator[3] = 0 - (node.Third + 4 * v * node.Fourth);
                numerator[4] = node.Fourth;
            }
            for (var i = 0; i <= derivativeOrder; i++)
            {
                var value = numerator[i];
                for (var j = 1; j <= i; j++)
                    value -= denominator[j] * quotient[i - j];
                quotient[i] = value / denominator[0];
                sum[i] += node.Simpson * quotient[i];
            }
        }
        return sum;
    }

    private static AreaNode[] ReadAreaNodes(int order)
    {
        var nodes = new AreaNode[AreaIntervals / 2];
        for (var i = 1; i <= nodes.Length; i++)
        {
            Interval t = (double)i / AreaIntervals;
            var u = 1 - t;
            Interval tn = 1;
            Interval un = 1;
            for (var j = 0; j <= order; j++)
            {
                tn *= t;
                un *= u;
            }
            var product = t * u;
            var linear = 1 - 2 * product;
            var coefficient = (i % 2 == 0 ? 2 : 4) * (i == nodes.Length ? 1 : 2);
            var simpson = (tn * un * coefficient) / ((tn + un).Square() * (3 * AreaIntervals));
            nodes[i - 1] = new(product, linear, (order + 3) * product, (order + 2) * linear, (order + 1) * product, simpson);
        }
        return nodes;
    }

    private static IntervalTaylor ComposeAngleSeries(Interval[] coefficients, IntervalTaylor x, int order)
    {
        var range = x[0];
        x[0] = default;
        IntervalTaylor result = default;
        IntervalTaylor power = (Interval)1;
        for (var k = 0; k <= order; k++)
        {
            result += power * ReadAngleDerivative(coefficients, range, k);
            power *= x;
        }
        return result;
    }

    private static Interval TargetAt(Interval squared)
    {
        var sinc = ReadAngleDerivative(Sinc, squared, 0);
        return ReadAngleDerivative(SineMinusAngleCosine, squared, 0) / (sinc.Square() * sinc);
    }

    private static Interval ReadAngleDerivative(Interval[] coefficients, Interval range, int derivative)
    {
        // Both analytic series alternate. Beyond these terms the differentiated
        // magnitudes decrease for the full half-angle range [0, pi/2].
        var last = coefficients.Length - 1;
        var tail = (coefficients[last] * RoundedBernstein.Binomial(last, derivative)).Magnitude;
        Interval value = new(-tail, tail);
        for (var i = last - 1; i >= derivative; i--)
            value = value * range + coefficients[i] * RoundedBernstein.Binomial(i, derivative);
        return value;
    }

    private static Interval[] MakeAngleCoefficients(bool numerator)
    {
        // In x = angle², these are sin(angle)/angle and
        // (sin(angle) - angle*cos(angle))/angle³.
        var coefficients = new Interval[16];
        Interval factorial = numerator ? 6 : 1;
        for (var i = 0; i < coefficients.Length; i++)
        {
            var sign = i % 2 == 0 ? 1 : -1;
            coefficients[i] = (Interval)(sign * (numerator ? 2 * i + 2 : 1)) / factorial;
            var power = 2 * i + (numerator ? 3 : 1);
            factorial *= (power + 1) * (power + 2);
        }
        return coefficients;
    }

    private readonly record struct AreaNode(Interval Product, Interval Linear, Interval Second, Interval Third,
        Interval Fourth, Interval Simpson);
}
