namespace TedToolkit.Geometry;

internal static partial class BrepCurveGeometry
{
    internal static CurvePointSolution[] SolvePoint(BrepEdge edge, Point3d point, CurvePointSearchOptions options)
    {
        try
        {
            return edge.Curve.SolvePoint(point, options, edge.Interval);
        }
        catch (NotSupportedException) when (edge.Curve is CurveOnSurface && options.Query == CurvePointQuery.Intersect)
        {
            var drop = edge.Curve.DropPoint(point, new(CurvePointQuery.Intersect, options.DistanceTolerance), edge.Interval);
            return drop.Solution is { } contact ? [contact] : [];
        }
        catch (NotSupportedException)
        {
            return RefinePointCandidates(edge, point, options);
        }
    }

    private static CurvePointSolution[] RefinePointCandidates(BrepEdge edge, Point3d point, CurvePointSearchOptions options)
    {
        var range = edge.Interval;
        if (range.Length == 0)
            return BSplineCurve.SolveLocalPointExtremum(edge.Curve, point, range.Min, options, range) is { } hit
                ? [hit] : [];

        var fitTolerance = Math.Max(options.DistanceTolerance / 8, 1e-12);
        var approximation = edge.Curve.ApproximateAsSpline(fitTolerance, [range.Min, range.Max],
            new(MatchParameterization: true, RecognizeCircularArcs: false));
        if (approximation.MaximumSampledDeviation > fitTolerance)
            throw new ArithmeticException("The edge could not be fitted closely enough to bound a point search.");

        // Account for approximation error in both the best distance and each candidate distance.
        var fitBand = Math.Min(double.MaxValue, options.DistanceTolerance + 2 * fitTolerance);
        var seeds = approximation.Curve.SolvePoint(point,
            options with { DistanceTolerance = fitBand, SingleResult = false }, range);
        var results = new List<CurvePointSolution>();
        foreach (var seed in seeds)
        {
            Refine(seed.Parameters.Min);
            if (seed.IsRange)
                Refine(seed.Parameters.Max);
        }
        return AnalyticCurvePointQueries.SelectResults(results, options);

        void Refine(double parameter)
        {
            if (BSplineCurve.SolveLocalPointExtremum(edge.Curve, point, parameter, options, range) is not { } solution)
                return;
            var resolution = 1e-12 * Math.Max(range.Length, Math.Abs(parameter));
            if (!results.Any(other => Math.Abs(other.Parameters.Min - solution.Parameters.Min) <= resolution &&
                other.Side == solution.Side))
                results.Add(solution);
        }
    }

    internal static BSplineCurve ToBoundedSpline(BrepEdge edge, double tolerance) =>
        ToBoundedSpline(edge.Curve, edge.Interval, tolerance);

    internal static BSplineCurve ToBoundedSpline(ICurve3d curve, ParameterInterval domain, double tolerance)
    {
        if (ReadExactAffineSpline(curve, domain) is { } exact)
            return exact;
        switch (curve)
        {
            case BoundedUvCurve bounded:
                return ToBoundedSpline(bounded.Source, domain, tolerance);
            case Circle3d { Radius: 0 } circle:
                return new LineSegment3d(circle.Center, circle.Center).ToBSplineCurve();
            case Circle3d circle:
                return new EllipticalArc3d(new(circle.Frame, circle.Radius, circle.Radius), domain.Min,
                    PlanarConic.SweepForSpline(domain)).ToBSplineCurve();
            case CircularArc3d arc:
                return new CircularArc3d(arc.Circle, domain.Min, domain.Max).ToBSplineCurve();
            case Ellipse3d ellipse:
                return new EllipticalArc3d(ellipse, domain.Min, PlanarConic.SweepForSpline(domain)).ToBSplineCurve();
            case EllipticalArc3d arc:
                return new EllipticalArc3d(arc.Ellipse, arc.StartAngleRadians + arc.SweepRadians * domain.Min,
                    arc.SweepRadians * domain.Length).ToBSplineCurve();
        }
        var fit = curve.ApproximateAsSpline(tolerance, [domain.Min, domain.Max],
            new(SplineRetention: SplineApproximationRetention.ReuseSource));
        return fit.Curve is BSplineCurve result && fit.MaximumSampledDeviation <= tolerance ? result :
            throw new ArithmeticException("The bounded curve could not be represented within the tolerance.");
    }

    internal static BSplineCurve? ReadExactAffineSpline(ICurve3d curve, ParameterInterval domain) => curve switch
    {
        BoundedUvCurve bounded => ReadExactAffineSpline(bounded.Source, domain),
        NormalizedCurveSpan normalized => ReadNormalizedSpline(normalized, domain),
        BSplineCurve spline => spline.Extract(domain),
        Parabola3d parabola when parabola.Domain.Contains(domain.Min) && parabola.Domain.Contains(domain.Max) =>
            parabola.ToBSplineCurve(domain),
        SurfaceIsoCurve3d iso => iso.ToBSplineCurve(domain),
        CurveOnSurface trace when trace.TryExtractExactIsoparametricCurve(domain, out var exact) => exact,
        HomogeneousBSplineCurve spline when spline.TryToBSplineCurve(out var cartesian) => cartesian.Extract(domain),
        BSplineCurve2d spline => ToProjectedSpline(spline.EmbeddedCurve, domain),
        HomogeneousBSplineCurve2d spline => ToProjectedSpline(spline.EmbeddedCurve, domain),
        Polyline3d polyline => polyline.ToBSplineCurve().Extract(domain),
        Line3d or LineSegment3d => new LineSegment3d(curve.Evaluate(domain.Min), curve.Evaluate(domain.Max)).ToBSplineCurve(),
        _ => null,
    };

    private static BSplineCurve? ReadNormalizedSpline(NormalizedCurveSpan span, ParameterInterval domain)
    {
        var (source, window, reverse) = span.ReadSourceWindow(domain);
        var spline = ReadExactAffineSpline(source, window);
        return (reverse ? spline?.Reverse() : spline)?.Reparameterize(domain);
    }

    // The unit endpoints reflect exactly and a Bezier span has no interior knots to round.
    internal static BSplineCurve? ReadUnitBezierSpan(NormalizedCurveSpan span) =>
        span.ReadFullSourceClock() is (BSplineCurve { IsClamped: true } curve, { Min: 0, Max: 1 }, var reversed) &&
        curve.ControlPoints.Length == curve.Degree + 1 ? (reversed ? curve.Reverse() : curve) : null;

    private static BSplineCurve ToProjectedSpline(HomogeneousBSplineCurve curve, ParameterInterval domain)
    {
        var bounded = curve.Extract(domain);
        if (bounded.Degree == 0)
            bounded = bounded.ElevateDegree(1);
        return bounded.ToFiniteCartesianSpline();
    }
}
