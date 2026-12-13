namespace TedToolkit.Geometry.Convert;

// A native plane keeps the affine definition, analytic clipping domain and cached spline independently.
internal sealed class LegacyPlanarSurface(Frame3d frame, Vector2d scales, Bounds2d analyticDomain,
    ISurface3d storedSpline, long splineForm = 0, long splineKnotType = 1) : ISurface3d
{
    private readonly PlanarSurface3d _plane = new(frame.Origin, frame.XAxis.Scale(scales.X), frame.YAxis.Scale(scales.Y));
    internal Frame3d Frame { get; } = frame;
    internal Vector2d Scales { get; } = scales;
    internal Bounds2d AnalyticDomain { get; } = analyticDomain;
    internal ISurface3d StoredSpline { get; } = storedSpline;
    internal long SplineForm { get; } = splineForm;
    internal long SplineKnotType { get; } = splineKnotType;

    public Point3d Evaluate(double u, double v)
    {
        if (!double.IsFinite(u))
            throw new ArgumentOutOfRangeException(nameof(u));
        if (!double.IsFinite(v))
            throw new ArgumentOutOfRangeException(nameof(v));
        return _plane.Evaluate(Clip(AnalyticDomain.U, u), Clip(AnalyticDomain.V, v));
    }

    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        (Evaluate(u, v), _plane.AxisU, _plane.AxisV);

    internal SurfaceDerivatives3d EvaluateJet(Point2d uv) =>
        new(Evaluate(uv.X, uv.Y), _plane.AxisU, _plane.AxisV, default, default, default);

    private static double Clip(ParameterInterval interval, double value)
    {
        if (!ParameterInterval.IsUnbounded(interval.Min) && value < interval.Min)
            return interval.Min;
        return !ParameterInterval.IsUnbounded(interval.Max) && value > interval.Max ? interval.Max : value;
    }
}
