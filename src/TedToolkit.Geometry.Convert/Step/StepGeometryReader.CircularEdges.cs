// Adapts circle_edge in SolidCore's solidcore-step/src/topology.rs. See NOTICE.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private static StepEdgeCurve BoundSplineEdgeWithCircularForm(ulong id, BSplineCurve spline, StepVertex start, StepVertex end,
        bool sameSense, double tolerance, bool hasAuthoredParameterCurve)
    {
        var circular = hasAuthoredParameterCurve ? null : ReadCircularSplineEdge(id, spline, start, end, sameSense);
        var authored = BoundSplineEdge(id, spline, start, end, sameSense, tolerance, projectToNearest: circular is not null);
        if (circular is null)
            return authored;
        return new(id, authored.Curve, authored.Interval, circular.Start, circular.End, circular.IsReversed, false)
        {
            CircularForm = ((Circle3d)circular.Curve, circular.Interval),
        };
    }

    private static StepEdgeCurve? ReadCircularSplineEdge(ulong id, BSplineCurve spline, StepVertex start, StepVertex end, bool sameSense)
    {
        const double slack = 1e-9 * Math.Tau;
        if (!TryReadSplineCircle(spline, out var circle, out var swept) || swept > Math.Tau + slack)
            return null;
        StepEdgeCurve candidate;
        try
        {
            candidate = BoundConic(id, circle, circle.Frame, circle.Radius, circle.Radius, start, end, sameSense);
        }
        catch (StepGeometryException)
        {
            return null;
        }
        if (start.Point == end.Point)
            return Math.Abs(swept - Math.Tau) <= slack ? candidate : null;
        var from = candidate.Interval.Min;
        if (from > Math.Tau - slack)
            from -= Math.Tau;
        return from + candidate.Interval.Length <= swept + slack ? candidate : null;
    }
}
