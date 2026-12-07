namespace TedToolkit.Geometry;

public static partial class SurfaceIntersections
{
    private readonly record struct SphereTrimSpan(Point2d[] Points, double Bound);

    private sealed partial class SphereSectionChart
    {
        private readonly record struct SphereCell(int FirstU, int FirstV, Bounds2d Patch, Bounds2d Fit);

        public SphereTrimSpan FitSpan(BSplineCurve span, double near, Point2d? previousEnd)
        {
            var domain = new ParameterInterval(span.DomainStart, span.DomainEnd);
            var sample = ToSphereUv(span, domain.Midpoint, near);
            var cell = FindCell(sample);
            var a = previousEnd ?? cell.Fit.Clamp(ToSphereUv(span, domain.Min, near));
            var b = cell.Fit.Clamp(ToSphereUv(span, domain.Max, near));
            var c = ToSphereUv(span, domain.Evaluate(1d / 3), near);
            var d = ToSphereUv(span, domain.Evaluate(2d / 3), near);
            var (first, second) = InterpolateCubicControls(a, b, c, d);
            Point2d[] uv = [a, cell.Fit.Clamp(first), cell.Fit.Clamp(second), b];
            var bound = cell.Fit.Clamp(a) == a &&
                SphereTraceChecks.TryConditionSpanLongitude(_frame, Form.Spline.ActiveSurfaceBounds.V, span, uv)
                ? BoundSphereLift(span, cell, uv) : double.PositiveInfinity;
            return new(uv, bound);
        }

        private Point2d ToSphereUv(BSplineCurve arc, double parameter, double near)
        {
            var (point, tangent) = arc.EvaluateWithDerivative(parameter);
            var inward = parameter == arc.DomainEnd ? tangent.Scale(-1) : tangent;
            return TraceCoordinates(point, near, inward, 0);
        }

        private SphereCell FindCell(Point2d uv)
        {
            var domain = Form.ModeledDomain;
            var point = domain.Clamp(uv);
            var surface = Form.Spline;
            var u = SplineBasis.FindSpan(surface.KnotsU, 2, point.X);
            var v = SplineBasis.FindSpan(surface.KnotsV, 2, point.Y);
            var patch = new Bounds2d(surface.KnotsU[u], surface.KnotsV[v], surface.KnotsU[u + 1], surface.KnotsV[v + 1]);
            if (!patch.TryIntersect(domain, out var active))
                throw new ArithmeticException("The sphere's spline patch is outside its modeled chart.");
            return new(u - 2, v - 2, patch, active);
        }
    }

    internal static (Point2d First, Point2d Second) InterpolateCubicControls(Point2d start, Point2d end,
        Point2d oneThird, Point2d twoThirds)
    {
        var x = FitAxis(start.X, end.X, oneThird.X, twoThirds.X);
        var y = FitAxis(start.Y, end.Y, oneThird.Y, twoThirds.Y);
        return (new(x.First, y.First), new(x.Second, y.Second));

        static (double First, double Second) FitAxis(double first, double last, double third, double twoThirds)
        {
            var chord = last - first;
            var a = 27 * (third - first) - chord;
            var b = 27 * (twoThirds - first) - 8 * chord;
            return (first + (2 * a - b) / 18, first + (2 * b - a) / 18);
        }
    }
}
