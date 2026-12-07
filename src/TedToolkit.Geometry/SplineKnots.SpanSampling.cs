namespace TedToolkit.Geometry;

public static partial class SplineKnots
{
    internal static double[] SampleActiveSpans(ReadOnlySpan<double> knots, int degree, int intervals)
    {
        var sites = new List<double> { knots[degree] };
        for (var i = degree; i < knots.Length - degree - 1; i++)
        {
            var a = knots[i];
            var b = knots[i + 1];
            if (a == b)
                continue;
            var increment = (b - a) / intervals;
            for (var j = 1; j < intervals; j++)
                sites.Add(a + j * increment);
            sites.Add(b);
        }
        return sites.ToArray();
    }
}
