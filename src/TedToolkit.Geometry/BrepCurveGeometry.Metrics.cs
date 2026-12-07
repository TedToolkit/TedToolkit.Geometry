namespace TedToolkit.Geometry;

internal static partial class BrepCurveGeometry
{
    internal static Bounds3d GetBounds(BrepEdge edge, bool tight, Bounds3d vertices)
    {
        var curve = edge.Curve;
        var interval = edge.Interval;
        var lower = curve.Evaluate(interval.Min);
        var upper = curve.Evaluate(interval.Max);
        if (!lower.IsFinite || !upper.IsFinite)
            throw new ArithmeticException("The edge endpoints are outside the finite coordinate range.");
        var ends = new Bounds3d(lower, upper);
        if (interval.Length == 0 || curve is Line3d or LineSegment3d)
            return !tight ? ends : EnclosedByVertices(ends) ? vertices : vertices.Union(ends);

        var (spline, domain, includeNativeKnots, padding) = GetBoundsSpline(curve, interval, ends);
        var loose = spline.GetEdgeControlBounds(domain).Expand(padding);
        if (!tight)
            return loose;

        if (EnclosedByVertices(loose))
            return vertices;
        return vertices.Union(spline.GetEdgeExtremumBounds(domain, includeNativeKnots).Expand(padding));

        bool EnclosedByVertices(Bounds3d bounds)
        {
            var roundoff = 1e-12 * (1 + bounds.MaximumMagnitude);
            return !vertices.IsInitial && vertices.Contains(bounds.Min, roundoff) && vertices.Contains(bounds.Max, roundoff);
        }
    }

    private static (BSplineCurve Spline, ParameterInterval Domain, bool IncludeNativeKnots, double Padding)
        GetBoundsSpline(ICurve3d curve, ParameterInterval interval, Bounds3d endpoints)
    {
        if (curve is BSplineCurve spline)
            return (spline, interval, true, 0);
        if (curve is Polyline3d polyline)
            return (polyline.ToBSplineCurve(), interval, true, 0);
        if (curve is HomogeneousBSplineCurve homogeneous)
        {
            if (homogeneous.TryToBSplineCurve(out var converted))
                return (converted, interval, true, 0);
            return (homogeneous.Extract(interval).ToFiniteCartesianSpline(), interval, false, 0);
        }
        if (curve is HermiteCurve3d hermite)
            return (hermite.ToBSplineCurve(), interval, false, 0);
        if (curve is Parabola3d parabola)
            return (parabola.WithDomain(interval).ToBSplineCurve(), interval, false, 0);
        if (curve is Hyperbola3d hyperbola)
            return (hyperbola.WithDomain(interval).ToBSplineCurve(), interval, false, 0);
        if (curve is CompositeCurve3d composite && composite.TryToBSplineCurve(out var joined))
            return (joined, interval, false, 0);
        if (curve is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d)
        {
            var exact = ToBoundedSpline(curve, interval, 0);
            return (exact, new(exact.DomainStart, exact.DomainEnd), false, 0);
        }

        var accuracy = Math.Max(1e-8, 64 * (double.BitIncrement(1) - 1) * endpoints.MaximumMagnitude);
        var fitted = ToBoundedSpline(curve, interval, accuracy);
        return (fitted, new(fitted.DomainStart, fitted.DomainEnd), false, accuracy);
    }

    internal static double GetLength(BrepEdge edge, double accuracy)
    {
        var curve = edge.Curve;
        var interval = edge.Interval;
        if (interval.Length == 0)
            return 0;

        var length = curve switch
        {
            Line3d line => line.Direction.Scale(interval.Length).Length,
            LineSegment3d line => line.End.OffsetFrom(line.Start).Scale(interval.Length).Length,
            Circle3d circle => circle.Radius * interval.Length,
            CircularArc3d arc => arc.Circle.Radius * interval.Length,
            BSplineCurve spline => spline.MeasureArcLengthAbsolute(interval, accuracy),
            Polyline3d polyline => polyline.ToBSplineCurve().MeasureArcLengthAbsolute(interval, accuracy),
            HomogeneousBSplineCurve spline => spline.Extract(interval).ToFiniteCartesianSpline()
                .MeasureArcLengthAbsolute(interval, accuracy),
            _ => IntegrateLength(curve, interval, accuracy),
        };
        if (!double.IsFinite(length))
            throw new ArithmeticException("The edge length exceeds the finite double-precision range.");
        return length;
    }

    private static double IntegrateLength(ICurve3d curve, ParameterInterval interval, double accuracy)
    {
        CurveApproximation.ValidateFiniteProjection(curve, interval);
        var cuts = curve switch
        {
            CompositeCurve3d composite => composite.GetKnots(interval),
            CurveOnSurface trace => trace.GetBreaks(interval).Select(site => site.Parameter).ToArray(),
            _ => [],
        };
        var start = interval.Min;
        var length = 0d;
        foreach (var end in cuts)
        {
            if (end <= start || end >= interval.Max)
                continue;
            length += Measure(start, end);
            start = end;
        }
        return length + Measure(start, interval.Max);

        double Measure(double lower, double upper) => SplineArcLength.IntegrateSpanAbsolute(lower, upper,
            accuracy * ((upper - lower) / interval.Length), Speed);

        double Speed(double parameter, SplineKnotSide side, double width)
        {
            var derivative = curve is CurveOnSurface trace
                ? trace.EvaluateWithDerivative(parameter, side).Derivative
                : curve.EvaluateJet(parameter, side).FirstDerivative;
            return derivative.Scale(width).Length;
        }
    }
}
