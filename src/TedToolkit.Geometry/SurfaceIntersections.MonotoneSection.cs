namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    // The trace is monotone in each coordinate that crosses a chart knot. Optional derivatives use the supplied trace parameter.
    internal static SplineSurfaceIntersectionCurve FitMonotoneSplineSection(BSplineSurface first, Bounds2d firstDomain,
        BSplineSurface second, Bounds2d secondDomain, Point3d origin, ParameterInterval interval,
        Func<double, (Point2d First, Point2d Second)> read, double tolerance,
        Func<double, (Vector2d First, Vector2d Second)>? derivative = null)
    {
        var (startA, startB) = read(interval.Min);
        var (endA, endB) = read(interval.Max);
        var cuts = new SortedDictionary<double, (Point2d First, Point2d Second)>
        {
            [interval.Min] = (startA, startB),
            [interval.Max] = (endA, endB),
        };
        AddCuts(first.KnotsU, firstChart: true, alongU: true);
        AddCuts(first.KnotsV, firstChart: true, alongU: false);
        AddCuts(second.KnotsU, firstChart: false, alongU: true);
        AddCuts(second.KnotsV, firstChart: false, alongU: false);
        var trace = new SectionTraceFit(origin, tolerance);
        var previous = cuts.First();
        foreach (var end in cuts.Skip(1))
        {
            var span = new ParameterInterval(previous.Key, end.Key);
            var (a, b) = read(span.Midpoint);
            var patchA = SectionPatch.At(first, firstDomain, a, origin);
            var patchB = SectionPatch.At(second, secondDomain, b, origin);
            trace.FitPatch(patchA, patchB, span, fraction =>
            {
                var (uvA, uvB) = fraction == 0 ? previous.Value : fraction == 1 ? end.Value : read(span.Evaluate(fraction));
                return new(patchA.Active.Clamp(uvA), patchB.Active.Clamp(uvB));
            }, monotoneU: false, derivative: derivative is null ? null : fraction =>
            {
                var (rateA, rateB) = derivative(span.Evaluate(fraction));
                return (new(rateA.X * span.Length, rateA.Y * span.Length), new(rateB.X * span.Length, rateB.Y * span.Length));
            });
            previous = end;
        }
        var fit = trace.Build();
        return new(fit.Curve, fit.First, fit.Second, fit.FirstBound, fit.SecondBound, SplineSectionKind.Crossing);

        void AddCuts(ReadOnlySpan<double> knots, bool firstChart, bool alongU)
        {
            var firstValue = Coordinate(startA, startB);
            var lastValue = Coordinate(endA, endB);
            var low = Math.Min(firstValue, lastValue);
            var high = Math.Max(firstValue, lastValue);
            var roundoff = 32 * (double.BitIncrement(1d) - 1) * Math.Max(1, Math.Max(Math.Abs(low), Math.Abs(high)));
            var forward = firstValue < lastValue;
            var position = double.NegativeInfinity;
            foreach (var knot in knots)
            {
                if (knot == position || knot - low <= roundoff || high - knot <= roundoff)
                    continue;
                position = knot;
                var lo = interval.Min;
                var hi = interval.Max;
                for (var i = 0; i < 53; i++)
                {
                    var middle = double.Lerp(lo, hi, .5);
                    var sample = read(middle);
                    var value = Coordinate(sample.First, sample.Second);
                    if (value == knot)
                    {
                        lo = hi = middle;
                        break;
                    }
                    if ((value < knot) == forward)
                        lo = middle;
                    else
                        hi = middle;
                }
                var parameter = double.Lerp(lo, hi, .5);
                if (!(parameter > interval.Min && parameter < interval.Max))
                    continue;
                // Both adjacent cells need the same endpoint at the exact knot.
                // The solved trace parameter can leave one chart coordinate rounded to either side.
                var (a, b) = cuts.TryGetValue(parameter, out var existing) ? existing : read(parameter);
                cuts[parameter] = firstChart ? (AtKnot(a, knot), b) : (a, AtKnot(b, knot));
            }

            double Coordinate(Point2d a, Point2d b)
            {
                var uv = firstChart ? a : b;
                return alongU ? uv.X : uv.Y;
            }

            Point2d AtKnot(Point2d uv, double knot) => alongU ? uv with { X = knot } : uv with { Y = knot };
        }
    }
}
