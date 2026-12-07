// Adapts the signed toroidal chart in SolidCore's solidcore-step/src/eval.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>Represents a circular toroidal surface with a signed major radius.</summary>
/// <remarks>
/// Both sweep U and tube V are angles in radians. The radial coefficient is MajorRadius + MinorRadius * cos(V).
/// </remarks>
public sealed class ToroidalSurface3d : ISurface3d
{
    /// <summary>Creates a toroidal chart, including horn, spindle and signed-major-radius forms.</summary>
    /// <param name="frame">The center and orientation of the toroidal surface.</param>
    /// <param name="majorRadius">The finite signed offset from the axis to the tube center.</param>
    /// <param name="minorRadius">The finite positive radius of the tube.</param>
    /// <param name="selectOuter">The optional branch hint carried by an exchange record.</param>
    /// <exception cref="ArgumentOutOfRangeException">A radius is invalid.</exception>
    public ToroidalSurface3d(Frame3d frame, double majorRadius, double minorRadius, bool? selectOuter = null)
    {
        if (!double.IsFinite(majorRadius))
            throw new ArgumentOutOfRangeException(nameof(majorRadius));
        RadialSurfaceEvaluation.RequirePositiveRadius(minorRadius, nameof(minorRadius));
        Frame = frame;
        MajorRadius = majorRadius;
        MinorRadius = minorRadius;
        SelectOuter = selectOuter;
    }

    /// <summary>Gets the center and orientation of the toroidal surface.</summary>
    public Frame3d Frame { get; }

    /// <summary>Gets the signed offset from the axis to the tube center.</summary>
    public double MajorRadius { get; }

    /// <summary>Gets the radius of the tube.</summary>
    public double MinorRadius { get; }

    /// <summary>Gets the optional branch hint. The evaluator uses the full angular chart.</summary>
    public bool? SelectOuter { get; }

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The resulting coordinates exceed the finite range.</exception>
    public Point3d Evaluate(double u, double v) => EvaluateWithDerivatives(u, v).Point;

    /// <inheritdoc/>
    /// <exception cref="ArgumentOutOfRangeException">A parameter is nonfinite.</exception>
    /// <exception cref="ArithmeticException">The point or a partial exceeds the finite range.</exception>
    public (Point3d Point, Vector3d DerivativeU, Vector3d DerivativeV) EvaluateWithDerivatives(double u, double v) =>
        RadialSurfaceEvaluation.Circular(Frame, u, v, MajorRadius, MinorRadius, 0);
}
