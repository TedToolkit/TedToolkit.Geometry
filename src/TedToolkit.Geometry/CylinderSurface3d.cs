namespace TedToolkit.Geometry;

/// <summary>Represents an unbounded circular cylinder. U is in radians and V is axial distance.</summary>
public sealed class CylinderSurface3d : ISurface3d
{
    /// <summary>Creates a cylinder centered on the frame's Z axis with U = 0 along its X axis.</summary>
    /// <param name="frame">The axis frame whose origin sets zero height.</param>
    /// <param name="radius">The finite positive cylinder radius.</param>
    /// <exception cref="ArgumentOutOfRangeException">The radius is invalid.</exception>
    public CylinderSurface3d(Frame3d frame, double radius)
    {
        RadialSurfaceEvaluation.RequirePositiveRadius(radius, nameof(radius));
        Frame = frame;
        Radius = radius;
    }

    /// <summary>Gets the axis frame.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the cylinder radius.</summary>
    public double Radius { get; }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The resulting coordinates exceed the finite range.</exception>
    public Point3d Evaluate(double u, double v) => EvaluateWithDerivatives(u, v).Point;

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point or a partial exceeds the finite range.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        RadialSurfaceEvaluation.Linear(Frame, u, v, Radius, 0);
}
