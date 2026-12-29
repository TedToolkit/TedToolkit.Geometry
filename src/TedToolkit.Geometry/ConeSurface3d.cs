namespace TedToolkit.Geometry;

/// <summary>Represents a circular cone parameterized by angle in radians and axial distance.</summary>
/// <remarks>The signed radius continues linearly through the apex.</remarks>
public sealed class ConeSurface3d : ISurface3d
{
    private readonly double _slope;

    /// <summary>Creates a cone with its zero-height section centered at the frame origin.</summary>
    /// <param name="frame">The axis frame with U = 0 along its X axis.</param>
    /// <param name="radiusAtOrigin">The finite nonnegative radius at zero height.</param>
    /// <param name="halfAngleRadians">The signed angle from the axis to the flank, with magnitude from 1e-12 to below π/2.</param>
    /// <exception cref="ArgumentOutOfRangeException">The radius or half angle is invalid.</exception>
    public ConeSurface3d(Frame3d frame, double radiusAtOrigin, double halfAngleRadians)
        : this(frame, radiusAtOrigin, halfAngleRadians, minimumAngle: 1e-12) { }

    // A STEP support keeps even a zero angle until its face bounds determine
    // the stored surface. This carrier evaluates the signed radius directly.
    internal static ConeSurface3d FromStep(Frame3d frame, double radiusAtOrigin, double halfAngleRadians) =>
        new(frame, radiusAtOrigin, halfAngleRadians, minimumAngle: 0);

    private ConeSurface3d(Frame3d frame, double radiusAtOrigin, double halfAngleRadians, double minimumAngle)
    {
        if (!(radiusAtOrigin >= 0 && double.IsFinite(radiusAtOrigin)))
            throw new ArgumentOutOfRangeException(nameof(radiusAtOrigin));
        if (!(Math.Abs(halfAngleRadians) >= minimumAngle && Math.Abs(halfAngleRadians) < Math.PI / 2))
            throw new ArgumentOutOfRangeException(nameof(halfAngleRadians));

        Frame = frame;
        RadiusAtOrigin = radiusAtOrigin;
        HalfAngleRadians = halfAngleRadians;
        _slope = Math.Tan(halfAngleRadians);
    }

    /// <summary>Gets the axis frame.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the radius at zero height.</summary>
    public double RadiusAtOrigin { get; }

    /// <summary>Gets the signed half angle in radians.</summary>
    public double HalfAngleRadians { get; }

    internal double Slope => _slope;

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The resulting coordinates exceed the finite range.</exception>
    public Point3d Evaluate(double u, double v) => EvaluateWithDerivatives(u, v).Point;

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point or a partial exceeds the finite range.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        RadialSurfaceEvaluation.Linear(Frame, u, v, RadiusAtOrigin, _slope);
}
