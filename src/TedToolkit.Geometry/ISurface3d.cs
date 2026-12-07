namespace TedToolkit.Geometry;

/// <summary>Represents a spatial surface evaluated in its own U and V parameters.</summary>
public interface ISurface3d
{
    /// <summary>Evaluates the location at the supplied surface parameters.</summary>
    /// <param name="u">A finite parameter in the surface's U domain.</param>
    /// <param name="v">A finite parameter in the surface's V domain.</param>
    /// <returns>The point on the surface.</returns>
    Point3d Evaluate(double u, double v);

    /// <summary>Evaluates the location and first partial derivatives in the original parameter units.</summary>
    /// <param name="u">A finite parameter in the surface's U domain.</param>
    /// <param name="v">A finite parameter in the surface's V domain.</param>
    /// <returns>The point and the partial derivatives along U and V.</returns>
    (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v);
}
