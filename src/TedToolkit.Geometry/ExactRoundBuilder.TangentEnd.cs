// Adapts the local end rib and rail cut of SolidCore's blend/fillet_geom/tangent_end_rib.rs. See NOTICE.

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryReadTangentCapWindow(Brep body, BrepVertexId vertex, BSplineSurface surface,
        BrepEdgeUse first, BrepEdgeUse second, out Bounds2d window)
    {
        window = Bounds2d.Empty;
        if (!ReadSide(first, out var a, out var b) || !ReadSide(second, out var c, out var d))
            return false;
        var domain = surface.ActiveSurfaceBounds;
        var firstFixedU = a.X == b.X;
        var secondFixedU = c.X == d.X;
        if (firstFixedU == secondFixedU || Math.Abs(a.X - c.X) > OpenChartRoundoff(domain.U) ||
            Math.Abs(a.Y - c.Y) > OpenChartRoundoff(domain.V))
            return false;
        var vertical = firstFixedU ? b : d;
        var horizontal = firstFixedU ? d : b;
        var result = new Bounds2d(vertical, horizontal);
        if (result.Width <= 0 || result.Height <= 0 || !domain.Contains(result.Min) || !domain.Contains(result.Max))
            return false;
        window = result;
        return true;

        bool ReadSide(BrepEdgeUse use, out Point2d near, out Point2d far)
        {
            var straight = TryReadOpenIsoTrim(surface, use.ParameterCurve, out var start, out var end);
            if (body.GetEdge(use.Edge).StartVertex != vertex)
                (start, end) = (end, start);
            near = new(start.X, start.Y);
            far = new(end.X, end.Y);
            return straight;
        }
    }

    private static bool FitsTangentCapBoundary(OpenCapSite cap, Bounds2d window, BrepEdgeUse[] boundary, BSplineCurve rib)
    {
        // This corner can be reentrant. The short replacement stays in the
        // window swept by the old edges and may enlarge the retained cap.
        var cutBounds = Bounds2d.Empty;
        foreach (var uv in rib.ControlPoints)
        {
            var point = new Point2d(uv.X, uv.Y);
            if (!window.Contains(point))
                return false;
            cutBounds = cutBounds.Include(point);
        }
        // A nonnegative spline basis is positive on its open knot spans.
        // An interior midpoint and controls in the window exclude a boundary
        // contact anywhere in that span. Check interior knots separately.
        var uSlack = OpenChartRoundoff(window.U);
        var vSlack = OpenChartRoundoff(window.V);
        var previous = rib.DomainStart;
        foreach (var knot in rib.Knots)
        {
            if (knot <= previous)
                continue;
            if (!Interior(double.Lerp(previous, knot, .5)) || (knot < rib.DomainEnd && !Interior(knot)))
                return false;
            if (knot == rib.DomainEnd)
                break;
            previous = knot;
        }
        foreach (var use in boundary)
        {
            if (use.Edge == cap.First || use.Edge == cap.Second)
                continue;
            var controls = OpenTrimControls(use.ParameterCurve);
            if (controls.Length == 0)
                return false;
            var bounds = Bounds2d.Empty;
            foreach (var control in controls)
                bounds = bounds.Include(control);
            if (cutBounds.U.TryIntersect(bounds.U, out _) && cutBounds.V.TryIntersect(bounds.V, out _))
                return false;
        }
        return true;

        bool Interior(double parameter)
        {
            var point = rib.Evaluate(parameter);
            return window.Min.X + uSlack < point.X && point.X < window.Max.X - uSlack &&
                window.Min.Y + vSlack < point.Y && point.Y < window.Max.Y - vSlack;
        }
    }

    private static double OpenChartRoundoff(ParameterInterval range) =>
        64 * (Math.BitIncrement(1d) - 1) * Math.Max(range.Length, range.MaximumMagnitude);

    private static bool TryReadOpenIsoTrim(BSplineSurface surface, ICurve3d trim, out Point3d a, out Point3d b)
    {
        a = trim.Evaluate(trim.DomainStart);
        b = trim.Evaluate(trim.DomainEnd);
        var domain = surface.ActiveSurfaceBounds;
        var uSlack = OpenChartRoundoff(domain.U);
        var vSlack = OpenChartRoundoff(domain.V);
        var fixedU = Math.Abs(a.X - b.X) <= uSlack;
        if (fixedU == (Math.Abs(a.Y - b.Y) <= vSlack))
            return false;
        var controls = OpenTrimControls(trim);
        if (controls.Length < 2)
            return false;
        var constant = fixedU ? a.X : a.Y;
        var constantSlack = fixedU ? uSlack : vSlack;
        var variableSlack = fixedU ? vSlack : uSlack;
        var variableStart = fixedU ? a.Y : a.X;
        var variableEnd = fixedU ? b.Y : b.X;
        var sign = Math.Sign(variableEnd - variableStart);
        var previous = variableStart;
        foreach (var point in controls)
        {
            var value = fixedU ? point.Y : point.X;
            if (Math.Abs((fixedU ? point.X : point.Y) - constant) > constantSlack ||
                sign * (value - previous) < -variableSlack || sign * (variableEnd - value) < -variableSlack)
                return false;
            previous = value;
        }
        constant = SnapOpenParameter(constant, fixedU ? domain.U : domain.V, fixedU ? surface.KnotsU : surface.KnotsV);
        a = fixedU ? new(constant, domain.V.Clamp(a.Y), 0) : new(domain.U.Clamp(a.X), constant, 0);
        b = fixedU ? new(constant, domain.V.Clamp(b.Y), 0) : new(domain.U.Clamp(b.X), constant, 0);
        return true;
    }

    private static double SnapOpenParameter(double value, ParameterInterval active, ReadOnlySpan<double> knots)
    {
        value = active.Clamp(value);
        var slack = OpenChartRoundoff(active);
        foreach (var knot in knots)
            if (active.Contains(knot) && Math.Abs(knot - value) <= slack)
                return knot;
        return value;
    }

    private static Point2d[] OpenTrimControls(ICurve3d trim) => trim switch
    {
        LineSegment3d line => [new(line.Start.X, line.Start.Y), new(line.End.X, line.End.Y)],
        BSplineCurve2d spline => spline.ControlPoints.ToArray(),
        BSplineCurve spline => Array.ConvertAll(spline.ControlPoints.ToArray(), point => new Point2d(point.X, point.Y)),
        _ => [],
    };
}
