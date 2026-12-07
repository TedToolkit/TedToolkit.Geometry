// Corresponds to Curve2::Spline in SolidCore's eval/geometry.rs and its evaluation in eval/pcurve.rs.

namespace TedToolkit.Geometry;

/// <summary>Represents an immutable polynomial B-spline in a two-dimensional parameter chart.</summary>
/// <remarks>The spatial interface embeds the two coordinates at Z = 0 for B-rep trim algorithms.</remarks>
public sealed class BSplineCurve2d : ICurve2d, ICurve3d
{
    private readonly Point2d[] _controls;
    private readonly HomogeneousBSplineCurve _embedded;

    internal HomogeneousBSplineCurve EmbeddedCurve => _embedded;

    /// <summary>Copies planar controls and an expanded knot vector.</summary>
    /// <param name="degree">The nonnegative degree, below the number of controls.</param>
    /// <param name="controlPoints">The finite planar controls.</param>
    /// <param name="knots">The finite nondecreasing knots, including unclamped ends and interior breaks.</param>
    /// <exception cref="ArgumentException">The controls, degree, or knots are invalid.</exception>
    public BSplineCurve2d(int degree, ReadOnlySpan<Point2d> controlPoints, ReadOnlySpan<double> knots)
    {
        var controls = new HomogeneousPoint3d[controlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
            controls[i] = new(new(controlPoints[i].X, controlPoints[i].Y, 0), 1);
        _embedded = new(degree, controls, knots);
        _controls = controlPoints.ToArray();
    }

    /// <summary>Gets the polynomial degree.</summary>
    public int Degree => _embedded.Degree;

    /// <summary>Gets the planar control points.</summary>
    public ReadOnlySpan<Point2d> ControlPoints => _controls;

    /// <summary>Gets the expanded knot vector.</summary>
    public ReadOnlySpan<double> Knots => _embedded.Knots;

    /// <inheritdoc cref="ICurve2d.DomainStart"/>
    public double DomainStart => _embedded.DomainStart;

    /// <inheritdoc cref="ICurve2d.DomainEnd"/>
    public double DomainEnd => _embedded.DomainEnd;

    /// <summary>Fits a planar polynomial spline of the requested degree without changing the active interval.</summary>
    /// <inheritdoc cref="HomogeneousBSplineCurve.ApproximateAsPolynomial" path="/param|/exception"/>
    public BSplineCurve2d ApproximateAsPolynomial(double tolerance, int degree,
        SplineInterpolationParameterization? parameterization = null, bool constrainEndpointTangents = false,
        CancellationToken cancellationToken = default) =>
        FromPolynomialFit(_embedded.ApproximateAsPolynomial(tolerance, degree, parameterization, constrainEndpointTangents, cancellationToken));

    internal static BSplineCurve2d FromPolynomialFit(BSplineCurve fit)
    {
        var spatial = fit.ControlPoints;
        var planar = new Point2d[spatial.Length];
        for (var i = 0; i < planar.Length; i++)
            planar[i] = new(spatial[i].X, spatial[i].Y);
        return new(fit.Degree, planar, fit.Knots);
    }

    /// <inheritdoc cref="ICurve2d.Evaluate"/>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The evaluated point is outside the finite range.</exception>
    public Point2d Evaluate(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var point = _embedded.Evaluate(parameter, side);
        return new(point.X, point.Y);
    }

    /// <inheritdoc cref="ICurve2d.EvaluateWithDerivative"/>
    /// <exception cref="ArgumentOutOfRangeException">The parameter or side is invalid.</exception>
    /// <exception cref="ArithmeticException">The point or derivative is outside the finite range.</exception>
    public (Point2d Point, Vector2d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        var (point, derivative) = _embedded.EvaluateWithDerivative(parameter, side);
        return (new(point.X, point.Y), new(derivative.X, derivative.Y));
    }

    Point3d ICurve3d.Evaluate(double parameter, SplineKnotSide side) => _embedded.Evaluate(parameter, side);

    CurveDerivatives3d ICurve3d.EvaluateJet(double parameter, SplineKnotSide side) => _embedded.EvaluateJet(parameter, side);
}
