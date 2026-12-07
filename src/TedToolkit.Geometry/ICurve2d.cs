namespace TedToolkit.Geometry;

/// <summary>Represents a parameterized planar curve, including a curve in a surface's UV chart.</summary>
public interface ICurve2d
{
    /// <summary>Gets the inclusive lower bound of the active parameter interval.</summary>
    double DomainStart { get; }

    /// <summary>Gets the inclusive upper bound of the active parameter interval.</summary>
    double DomainEnd { get; }

    /// <summary>Evaluates a point in the plane from the selected side of an interior joint.</summary>
    /// <param name="parameter">A finite parameter in the active interval.</param>
    /// <param name="side">The span to use at an interior joint. An endpoint uses its in-domain span.</param>
    /// <returns>The point in planar coordinates.</returns>
    Point2d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right);

    /// <summary>Evaluates the planar point and first parametric derivative.</summary>
    /// <param name="parameter">A finite parameter in the active interval.</param>
    /// <param name="side">The span to use at an interior joint. An endpoint uses its in-domain span.</param>
    /// <returns>The point and derivative in the original parameter units.</returns>
    (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right);
}
