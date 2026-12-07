namespace TedToolkit.Geometry;

/// <summary>A conic evaluated in its original parameter and projected onto the XY plane.</summary>
public sealed class ConicCurve2d : ICurve2d
{
    /// <summary>Creates a two-dimensional conic from an embedded conic.</summary>
    /// <param name="conic">A circle, ellipse, circular or elliptical arc, parabola, or hyperbola.</param>
    /// <exception cref="ArgumentNullException">The conic is null.</exception>
    /// <exception cref="ArgumentException">The curve type is outside the supported conic family.</exception>
    public ConicCurve2d(ICurve3d conic)
    {
        ArgumentNullException.ThrowIfNull(conic);
        if (!Supports(conic))
            throw new ArgumentException("The curve must be a supported conic.", nameof(conic));
        Conic = conic;
    }

    /// <summary>The embedded conic supplying the planar coordinates.</summary>
    public ICurve3d Conic { get; }

    /// <inheritdoc/>
    public double DomainStart => Conic.DomainStart;

    /// <inheritdoc/>
    public double DomainEnd => Conic.DomainEnd;

    /// <inheritdoc/>
    public Point2d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = Conic.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    /// <inheritdoc/>
    public (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var jet = Conic.EvaluateJet(parameter, side);
        var point = jet.Position;
        var derivative = jet.FirstDerivative;
        return (new(point.X, point.Y), new(derivative.X, derivative.Y));
    }

    internal static bool Supports(ICurve3d conic) =>
        conic is Circle3d or CircularArc3d or Ellipse3d or EllipticalArc3d or Parabola3d or Hyperbola3d;
}
