// Adapts closed chart relocation in solidcore-step/src/assembly/{seams,reseam}.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static PreparedStepFace StartSplineClearOfFace(PreparedStepFace face, StepFaceTopology topology, double tolerance)
    {
        if (face.Seam is not null || face.Surface is not BSplineSurface spline)
            return face;
        var support = new PeriodicSplineSurface3d(spline);
        var swapped = !support.IsPeriodicU && support.IsPeriodicV;
        if (swapped)
        {
            spline = spline.SwapUV();
            support = new(spline);
        }
        if (!support.IsPeriodicU || support.IsPeriodicV || face.Bounds.Edges.Count == 0)
            return face;

        var projector = new SurfaceProjector(support);
        var period = support.DomainU.Length;
        var firstKnot = support.DomainU.Min;
        var slack = 1e-9 * period;
        var poles = ReadSplineChartPoles(spline, support);
        var spans = new List<ParameterInterval>(face.Bounds.Edges.Count);
        ParameterInterval? widest = null;
        FaceBoundaryUse[]? widestLoop = null;
        foreach (var loop in face.Bounds.Edges)
        {
            if (!TryTraceSplineChart(loop, topology, projector, period, poles, tolerance, out var span, out var winds) || winds)
                return face;
            spans.Add(span);
            if (widest is null || span.Length > widest.Value.Length)
                (widest, widestLoop) = (span, loop);
        }
        if (widest is not { } occupied || widestLoop is null)
            return face;

        double start;
        if (occupied.Length < period - slack)
        {
            if (!spans.Any(CrossesOldSeam) || FindSplineSeamGap(spans.ToArray(), support.DomainU) is not { } gap)
                return face;
            start = gap;
        }
        else
        {
            var seam = widestLoop.GroupBy(use => use.Edge)
                .FirstOrDefault(group => group.Any(use => use.IsReversed) && group.Any(use => !use.IsReversed));
            if (seam is null)
                return face;
            var edge = topology.Modeled[seam.Key];
            if (!projector.TryProject(edge.Curve.Evaluate(edge.Interval.Midpoint), out var hit, tolerance))
                return face;
            start = hit.Parameters.X;
        }

        start = firstKnot + PeriodicParameterMath.PositiveRemainder(start - firstKnot, period);
        if (start - firstKnot <= slack || support.DomainU.Max - start <= slack)
            return face;
        return spline.MoveClosedUSeam(start) is { } restarted
            ? face with { Surface = swapped ? restarted.SwapUV() : restarted } : face;

        bool CrossesOldSeam(ParameterInterval span)
        {
            var cut = firstKnot + Math.Floor((span.Max - firstKnot) / period) * period;
            return cut - span.Min > slack && span.Max - cut > slack;
        }
    }

    internal static double? FindSplineSeamGap(ReadOnlySpan<ParameterInterval> occupied, ParameterInterval period)
    {
        var length = period.Length;
        if (!(length > 0 && double.IsFinite(length) && double.IsFinite(period.Min) && double.IsFinite(period.Max)))
            return null;

        var parts = new List<ParameterInterval>();
        foreach (var span in occupied)
        {
            if (!double.IsFinite(span.Min) || !double.IsFinite(span.Max))
                continue;
            var width = Math.Max(0, span.Length);
            if (width >= length)
                return null;
            var a = period.Min + PeriodicParameterMath.PositiveRemainder(Math.Min(span.Min, span.Max) - period.Min, length);
            var b = a + width;
            if (b <= period.Max)
            {
                parts.Add(new(a, b));
            }
            else
            {
                parts.Add(new(a, period.Max));
                parts.Add(new(period.Min, b - length));
            }
        }

        if (parts.Count == 0)
            return null;
        parts.Sort(static (first, second) => first.Min.CompareTo(second.Min));
        var bestWidth = 0d;
        var bestStart = 0d;
        var last = parts[0].Max;
        foreach (var part in parts)
        {
            var width = part.Min - last;
            if (width > bestWidth)
                (bestWidth, bestStart) = (width, last);
            last = Math.Max(last, part.Max);
        }

        var wrapped = (period.Max - last) + (parts[0].Min - period.Min);
        if (wrapped >= bestWidth)
            (bestWidth, bestStart) = (wrapped, last);
        if (bestWidth <= 0)
            return null;
        var middle = period.Min + PeriodicParameterMath.PositiveRemainder(bestStart - period.Min + bestWidth * .5, length);
        var margin = 1e-6 * length;
        return middle > period.Min + margin && middle < period.Max - margin ? middle : null;
    }

    internal static Point3d[] ReadSplineChartPoles(BSplineSurface spline, PeriodicSplineSurface3d support)
    {
        var poles = new List<Point3d>(2);
        foreach (var v in new[] { support.DomainV.Min, support.DomainV.Max })
            if (spline.TryClassifyCollapsedIsocurve(SurfaceParameterAxis.U, v, out var collapsed) && collapsed)
                poles.Add(spline.Evaluate(support.DomainU.Min, v));
        return [.. poles];
    }

    private static bool TryTraceSplineChart(FaceBoundaryUse[] loop, StepFaceTopology topology, SurfaceProjector projector,
        double period, Point3d[] poles, double tolerance, out ParameterInterval span, out bool winds) =>
        TryTraceSplineChart(loop.Select(use => topology.Modeled[use.Edge] with { IsReversed = use.IsReversed }),
            projector, period, poles, tolerance, out span, out winds);

    internal static bool TryTraceSplineChart(IEnumerable<SurfaceBoundaryEdge> loop, SurfaceProjector projector,
        double period, Point3d[] poles, double tolerance, out ParameterInterval span, out bool winds)
    {
        span = default;
        winds = false;
        var first = 0d;
        var minimum = double.PositiveInfinity;
        var maximum = double.NegativeInfinity;
        Point2d? last = null;
        foreach (var edge in loop)
        {
            for (var i = 0; i <= SlitSamples; i++)
            {
                var station = edge.IsReversed ? SlitSamples - i : i;
                var parameter = edge.Interval.Evaluate(station / (double)SlitSamples);
                var point = edge.Curve.Evaluate(parameter, station == SlitSamples ? SplineKnotSide.Left : SplineKnotSide.Right);
                if (poles.Any(pole => point.OffsetFrom(pole).Length <= tolerance))
                    continue;
                if (!projector.TryProject(point, out var hit, tolerance, last))
                    return false;
                var u = hit.Parameters.X;
                if (last is { } previous)
                    u += Math.Round((previous.X - u) / period) * period;
                else
                    first = u;
                last = new(u, hit.Parameters.Y);
                minimum = Math.Min(minimum, u);
                maximum = Math.Max(maximum, u);
            }
        }
        if (last is not { } end)
            return false;
        span = new(minimum, maximum);
        winds = Math.Abs(end.X - first) > .5 * period;
        return true;
    }
}
