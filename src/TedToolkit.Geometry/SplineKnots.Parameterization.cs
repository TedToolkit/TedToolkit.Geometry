namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    internal static double[] MapAxis(double[] knots, (double Start, double End) source, ParameterInterval target)
    {
        if (source.Start == target.Min && source.End == target.Max)
            return knots;
        var result = new double[knots.Length];
        MapAffine(knots, result, source.Start, source.End, target);
        ValidateMappedKnots(knots, result);
        return result;
    }

    internal static void MapAffine(ReadOnlySpan<double> knots, Span<double> mapped, double start, double end, ParameterInterval target)
    {
        var width = end - start;
        var targetWidth = target.Max - target.Min;
        var sourcePower = Math.ILogB(width);
        var targetPower = Math.ILogB(targetWidth);
        var fraction = Math.ScaleB(targetWidth, -targetPower) / Math.ScaleB(width, -sourcePower);
        var scalePower = targetPower - sourcePower;
        for (var i = 0; i < knots.Length; i++)
        {
            var knot = knots[i];
            if (knot == start)
                mapped[i] = target.Min;
            else if (knot == end)
                mapped[i] = target.Max;
            else
                mapped[i] = MapKnot(knot, start, end, target, fraction, scalePower);
        }
    }

    internal static void ValidateMappedKnots(ReadOnlySpan<double> source, ReadOnlySpan<double> mapped)
    {
        for (var i = 0; i < mapped.Length; i++)
        {
            if (!double.IsFinite(mapped[i]) || (i > 0 && source[i] != source[i - 1] && mapped[i] <= mapped[i - 1]))
                throw new ArithmeticException("The parameter map cannot represent all distinct knots in increasing order.");
        }
        if (!double.IsFinite(mapped[^1] - mapped[0]))
            throw new ArithmeticException("The mapped knot vector exceeds the finite parameter range.");
    }

    private static double MapKnot(double knot, double start, double end, ParameterInterval target, double fraction, int scalePower)
    {
        // Use the closest endpoint and scale both terms before the multiply-add. The affine
        // ratio itself need not fit in a double for the mapped knot to be representable.
        var fromStart = knot - start;
        var fromEnd = knot - end;
        var fromRight = fromStart > -fromEnd;
        var delta = fromRight ? fromEnd : fromStart;
        var anchor = fromRight ? target.Max : target.Min;
        var deltaPower = Math.ILogB(delta);
        var termPower = deltaPower + scalePower;
        var power = anchor == 0 ? termPower : Math.Max(termPower, Math.ILogB(anchor));
        var scaledDelta = Math.ScaleB(Math.ScaleB(delta, -deltaPower), termPower - power);
        var mapped = Math.FusedMultiplyAdd(scaledDelta, fraction, Math.ScaleB(anchor, -power));
        return Math.ScaleB(mapped, power);
    }
}
