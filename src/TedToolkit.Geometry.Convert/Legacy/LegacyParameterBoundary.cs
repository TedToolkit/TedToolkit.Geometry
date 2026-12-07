namespace TedToolkit.Geometry.Convert;

internal sealed class LegacyParameterBoundary(ICurve3d source, int dimension) : ICurve2d
{
    internal ICurve3d Source { get; } = source;
    internal int Dimension { get; } = dimension;

    public double DomainStart => Source.DomainStart;

    public double DomainEnd => Source.DomainEnd;

    public Point2d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = Source.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    public (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var jet = Source.EvaluateJet(parameter, side);
        return (new(jet.Position.X, jet.Position.Y), new(jet.FirstDerivative.X, jet.FirstDerivative.Y));
    }
}
