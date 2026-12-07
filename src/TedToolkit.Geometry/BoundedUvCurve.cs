namespace TedToolkit.Geometry;

// Limits traversal to a portion of an authored trim without changing its parameter units.
internal sealed class BoundedUvCurve : ICurve2d, ICurve3d
{
    private readonly ICurve2d? _uv;

    internal BoundedUvCurve(ICurve3d source, ParameterInterval interval)
    {
        GeometryDepth = GeometryNesting.Include(source, nameof(source));
        if (!(source.DomainStart <= interval.Min && interval.Min < interval.Max && interval.Max <= source.DomainEnd))
            throw new ArgumentException("The trim lies outside its UV curve domain.", nameof(interval));
        _uv = source as ICurve2d;
        Source = source;
        Interval = interval;
    }

    internal ICurve3d Source { get; }
    internal int GeometryDepth { get; }
    internal ParameterInterval Interval { get; }

    public double DomainStart => Interval.Min;
    public double DomainEnd => Interval.Max;

    public Point2d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var at = GetSide(parameter, side);
        if (_uv is { } uv)
            return uv.Evaluate(parameter, at);
        var point = Source.Evaluate(parameter, at);
        return new(point.X, point.Y);
    }

    public (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var at = GetSide(parameter, side);
        if (_uv is { } uv)
            return uv.EvaluateWithDerivative(parameter, at);
        var jet = Source.EvaluateJet(parameter, at);
        return (new(jet.Position.X, jet.Position.Y), new(jet.FirstDerivative.X, jet.FirstDerivative.Y));
    }

    Point3d ICurve3d.Evaluate(double parameter, SplineKnotSide side) => Source.Evaluate(parameter, GetSide(parameter, side));

    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side) => Source.EvaluateJet(parameter, GetSide(parameter, side));

    internal SplineKnotSide GetSide(double parameter, SplineKnotSide side)
    {
        if (!(parameter >= DomainStart && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));
        return parameter == DomainStart ? SplineKnotSide.Right : parameter == DomainEnd ? SplineKnotSide.Left : side;
    }
}
