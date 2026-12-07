// Adapts SolidCore's eval/pcurve.rs::flux_pieces. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Plans integration along spline curves in a surface parameter chart.</summary>
public static class UvCurveIntegration
{
    private const int MaxFluxIntervals = 64;

    /// <summary>Partitions a UV spline for boundary integration of a surface flux.</summary>
    /// <param name="curve">The spline whose active interval is partitioned in increasing parameter order.</param>
    /// <returns>
    /// One interval for each nonempty span of a degree-one polynomial spline and two for every other span.
    /// If this would exceed 64 intervals, subdivisions are spread evenly over the active domain.
    /// </returns>
    /// <remarks>Subdivisions that coincide in double precision produce a single breakpoint.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="NotSupportedException">The curve is neither a polynomial nor a homogeneous UV spline.</exception>
    public static ParameterInterval[] GetFluxIntervals(this ICurve2d curve)
    {
        ArgumentNullException.ThrowIfNull(curve);
        return curve switch
        {
            BSplineCurve2d spline => Partition(spline.Knots, spline.Degree, spline.Degree == 1 ? 1 : 2),
            HomogeneousBSplineCurve2d spline => Partition(spline.Knots, spline.Degree, 2),
            _ => throw new NotSupportedException("Flux intervals require a UV spline."),
        };
    }

    private static ParameterInterval[] Partition(ReadOnlySpan<double> knots, int degree, int perSpan)
    {
        var active = knots[degree..(knots.Length - degree)];
        var spanCount = 0;
        for (var i = 1; i < active.Length; i++)
            if (active[i - 1] < active[i])
                spanCount++;

        if (spanCount > MaxFluxIntervals / perSpan)
        {
            var uniform = new List<ParameterInterval>(MaxFluxIntervals);
            AppendEvenIntervals(uniform, active[0], active[^1], MaxFluxIntervals);
            return uniform.ToArray();
        }

        var intervals = new List<ParameterInterval>(spanCount * perSpan);
        for (var i = 1; i < active.Length; i++)
            if (active[i - 1] < active[i])
                AppendEvenIntervals(intervals, active[i - 1], active[i], perSpan);
        return intervals.ToArray();
    }

    private static void AppendEvenIntervals(List<ParameterInterval> result, double start, double end, int pieces)
    {
        var lower = start;
        for (var i = 1; i < pieces; i++)
        {
            var upper = double.Lerp(start, end, (double)i / pieces);
            if (lower < upper && upper < end)
            {
                result.Add(new(lower, upper));
                lower = upper;
            }
        }
        result.Add(new(lower, end));
    }
}
