namespace TedToolkit.Geometry;

/// <summary>Represents a sphere with longitude U and latitude V, both in radians.</summary>
public sealed class SphereSurface3d : ISurface3d
{
    /// <summary>Creates a sphere whose equator and zero longitude are defined by the frame.</summary>
    /// <param name="frame">The frame whose origin is the center and whose Z axis points north.</param>
    /// <param name="radius">The finite positive sphere radius.</param>
    /// <exception cref="ArgumentOutOfRangeException">The radius is invalid.</exception>
    public SphereSurface3d(Frame3d frame, double radius)
    {
        RadialSurfaceEvaluation.RequirePositiveRadius(radius, nameof(radius));
        Frame = frame;
        Radius = radius;
    }

    /// <summary>Gets the frame setting the center and angular coordinates.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the sphere radius.</summary>
    public double Radius { get; }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The resulting coordinates exceed the finite range.</exception>
    public Point3d Evaluate(double u, double v) => EvaluateWithDerivatives(u, v).Point;

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point or a partial exceeds the finite range.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        RadialSurfaceEvaluation.Circular(Frame, u, v, 0, Radius, 0);
}
