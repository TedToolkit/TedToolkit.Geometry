namespace TedToolkit.Geometry;

/// <summary>Represents a ring torus. Both sweep U and tube V are angles in radians.</summary>
public sealed class TorusSurface3d : ISurface3d
{
    /// <summary>Creates a ring torus with an optional phase for its tube angle.</summary>
    /// <param name="frame">The frame whose origin is the center and whose Z axis is the symmetry axis.</param>
    /// <param name="majorRadius">The distance from the axis to the centers of the tube circles.</param>
    /// <param name="minorRadius">The finite positive tube radius, smaller than the major radius.</param>
    /// <param name="tubeStartRadians">The tube angle at V = 0, in radians within one turn of zero.</param>
    /// <exception cref="ArgumentOutOfRangeException">A radius or the phase is invalid.</exception>
    public TorusSurface3d(Frame3d frame, double majorRadius, double minorRadius, double tubeStartRadians = 0)
    {
        RadialSurfaceEvaluation.RequirePositiveRadius(majorRadius, nameof(majorRadius));
        RadialSurfaceEvaluation.RequirePositiveRadius(minorRadius, nameof(minorRadius));
        if (minorRadius >= majorRadius)
            throw new ArgumentOutOfRangeException(nameof(minorRadius), "A ring torus requires a smaller tube radius.");
        if (!(Math.Abs(tubeStartRadians) <= Math.Tau))
            throw new ArgumentOutOfRangeException(nameof(tubeStartRadians));

        Frame = frame;
        MajorRadius = majorRadius;
        MinorRadius = minorRadius;
        TubeStartRadians = tubeStartRadians;
    }

    /// <summary>Gets the frame defining the torus center and angular coordinates.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the distance from the axis to the tube centerline.</summary>
    public double MajorRadius { get; }

    /// <summary>Gets the radius of the tube.</summary>
    public double MinorRadius { get; }

    /// <summary>Gets the tube angle at V = 0, in radians.</summary>
    public double TubeStartRadians { get; }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The resulting coordinates exceed the finite range.</exception>
    public Point3d Evaluate(double u, double v) => EvaluateWithDerivatives(u, v).Point;

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point or a partial exceeds the finite range.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        RadialSurfaceEvaluation.Circular(Frame, u, v, MajorRadius, MinorRadius, TubeStartRadians);
}
