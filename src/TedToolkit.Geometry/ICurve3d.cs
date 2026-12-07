namespace TedToolkit.Geometry;

/// <summary>A parameterized spatial curve with one-sided derivative evaluation.</summary>
public interface ICurve3d
{
    /// <summary>The inclusive lower bound of the natural parameter domain.</summary>
    double DomainStart { get; }

    /// <summary>The inclusive upper bound of the natural parameter domain.</summary>
    double DomainEnd { get; }

    /// <summary>Evaluates the position on the requested side of an interior joint.</summary>
    /// <param name="parameter">A finite parameter within the natural domain.</param>
    /// <param name="side">The side at an interior joint. A domain endpoint uses its in-domain limit.</param>
    /// <remarks>The default implementation reads the position from the derivative jet.</remarks>
    Point3d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right) => EvaluateJet(parameter, side).Position;


    /// <summary>Evaluates the position, first and second derivatives, and the third derivative when available.</summary>
    /// <param name="parameter">A finite parameter within the natural domain.</param>
    /// <param name="side">The side at an interior joint. A domain endpoint uses its in-domain limit.</param>
    CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side);
}
