// Corresponds to Curve2::RationalSpline in SolidCore's eval/geometry.rs and its evaluation in eval/pcurve.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents two weighted numerator coordinates and their homogeneous weight.</summary>
/// <param name="Numerator">The coordinates before division by the weight.</param>
/// <param name="Weight">The signed homogeneous weight, which can be zero.</param>
public readonly record struct HomogeneousPoint2d(Vector2d Numerator, double Weight);

/// <summary>Represents an immutable planar spline with signed or zero homogeneous weights.</summary>
/// <remarks>The spatial interface embeds the projected coordinates at Z = 0 for B-rep trim algorithms.</remarks>
public sealed class HomogeneousBSplineCurve2d : ICurve2d, ICurve3d
{
    private readonly HomogeneousPoint2d[] _controls;
    private readonly HomogeneousBSplineCurve _embedded;

    internal HomogeneousBSplineCurve EmbeddedCurve => _embedded;

    /// <summary>Copies homogeneous planar controls and their expanded knot vector.</summary>
    /// <param name="degree">The nonnegative degree, below the number of controls.</param>
    /// <param name="controlPoints">Finite numerators and weights, including zero weights with nonzero numerators.</param>
    /// <param name="knots">The finite nondecreasing knots, including unclamped ends and interior breaks.</param>
    /// <exception cref="ArgumentException">The controls, degree, or knots are invalid.</exception>
    public HomogeneousBSplineCurve2d(int degree, ReadOnlySpan<HomogeneousPoint2d> controlPoints, ReadOnlySpan<double> knots)
    {
        var controls = new HomogeneousPoint3d[controlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(new(controlPoints[i].Numerator.X, controlPoints[i].Numerator.Y, 0), controlPoints[i].Weight);
        _embedded = new(degree, controls, knots);
        _controls = controlPoints.ToArray();
    }

    /// <summary>Gets the polynomial degree.</summary>
    public int Degree => _embedded.Degree;

    /// <summary>Gets the homogeneous controls in traversal order.</summary>
    public ReadOnlySpan<HomogeneousPoint2d> ControlPoints => _controls;

    /// <summary>Gets the expanded knot vector.</summary>
    public ReadOnlySpan<double> Knots => _embedded.Knots;

    /// <inheritdoc cref="ICurve2d.DomainStart"/>
    public double DomainStart => _embedded.DomainStart;

    /// <inheritdoc cref="ICurve2d.DomainEnd"/>
    public double DomainEnd => _embedded.DomainEnd;

    /// <summary>Fits a planar polynomial spline to the projected curve on its active interval.</summary>
    /// <inheritdoc cref="HomogeneousBSplineCurve.ApproximateAsPolynomial" path="/param|/remarks|/exception"/>
    public BSplineCurve2d ApproximateAsPolynomial(double tolerance, int degree = 3,
        SplineInterpolationParameterization? parameterization = null, bool constrainEndpointTangents = false,
        CancellationToken cancellationToken = default) =>
        BSplineCurve2d.FromPolynomialFit(_embedded.ApproximateAsPolynomial(tolerance, degree, parameterization,
            constrainEndpointTangents, cancellationToken));

    /// <summary>Evaluates the numerator and weight before projection, including a zero evaluated weight.</summary>
    /// <param name="parameter">A finite parameter in the active interval.</param>
    /// <param name="side">The span at an interior knot.</param>
    /// <returns>The homogeneous value of the curve.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    public HomogeneousPoint2d EvaluateHomogeneous(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = _embedded.EvaluateHomogeneous(parameter, side);
        return new(new(point.Numerator.X, point.Numerator.Y), point.Weight);
    }

    /// <inheritdoc cref="ICurve2d.Evaluate"/>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The evaluated weight is zero or the projected point is outside the finite range.</exception>
    public Point2d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = _embedded.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    /// <inheritdoc cref="ICurve2d.EvaluateWithDerivative"/>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">A projected value exceeds the finite range or the weight is zero.</exception>
    public (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var (point, derivative) = _embedded.EvaluateWithDerivative(parameter, side);
        return (new(point.X, point.Y), new(derivative.X, derivative.Y));
    }

    Point3d ICurve3d.Evaluate(double parameter, SplineKnotSide side) => _embedded.Evaluate(parameter, side);

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) => _embedded.EvaluateJet(parameter, side);
}
