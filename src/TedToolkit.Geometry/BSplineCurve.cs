// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted to C# from SMLib's SmNurbsCrv.cpp (sm_BasisDerivs, sm_CrvRationalBasisDerivs,
// sm_CrvDerivs) and NL_BasisBasic.cpp (N_BasisFindSpan), v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>
/// An immutable B-spline curve in three dimensions.
/// Providing weights gives a rational B-spline (NURBS).
/// </summary>
public sealed partial class BSplineCurve : ICurve3d
{
    private readonly Point3d[] _controlPoints;
    private readonly double[] _knots;
    private readonly double[] _weights;

    /// <summary>
    /// Constructs a curve and copies the supplied data.
    /// </summary>
    /// <param name="degree">The polynomial degree, at least one and less than the control point count.</param>
    /// <param name="controlPoints">Finite Cartesian control point coordinates.</param>
    /// <param name="knots">
    /// The expanded, nondecreasing knot vector. Each end occurs degree + 1 times.
    /// An interior knot can occur at most degree times.
    /// </param>
    /// <param name="weights">One positive finite weight per control point, or empty for a polynomial curve.</param>
    /// <exception cref="ArgumentException">The curve data does not satisfy the stated constraints.</exception>
    public BSplineCurve(
        int degree,
        ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knots,
        ReadOnlySpan<double> weights = default)
        : this(degree, controlPoints, knots, weights, requireClamped: true)
    {
    }

    private BSplineCurve(
        int degree,
        ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knots,
        ReadOnlySpan<double> weights,
        bool requireClamped,
        bool allowBreaks = false)
    {
        if (degree < 1 || degree >= controlPoints.Length)
            throw new ArgumentOutOfRangeException(nameof(degree));
        if (knots.Length != (long)controlPoints.Length + degree + 1)
            throw new ArgumentException("Knot count must equal the control point count plus degree plus one.", nameof(knots));
        if (!weights.IsEmpty && weights.Length != controlPoints.Length)
            throw new ArgumentException("Provide one weight per control point.", nameof(weights));

        foreach (var point in controlPoints)
        {
            if (!point.IsFinite)
                throw new ArgumentException("Control point coordinates must be finite.", nameof(controlPoints));
        }

        foreach (var weight in weights)
        {
            if (!double.IsFinite(weight) || weight <= 0)
                throw new ArgumentException("Weights must be positive and finite.", nameof(weights));
        }

        SplineBasis.ValidateKnots(knots, degree, controlPoints.Length, nameof(knots), requireClamped, allowBreaks);
        Degree = degree;
        _controlPoints = controlPoints.ToArray();
        _knots = knots.ToArray();
        _weights = weights.ToArray();
    }

    /// <summary>Creates a curve from an expanded knot vector that may be unclamped at either end.</summary>
    /// <param name="degree">The polynomial degree, at least one and less than the control point count.</param>
    /// <param name="controlPoints">Finite Cartesian control point coordinates.</param>
    /// <param name="knots">The finite, nondecreasing knots. The active domain is bounded by indices degree and control point count.</param>
    /// <param name="weights">One positive finite weight per control point, or empty for a polynomial curve.</param>
    /// <exception cref="ArgumentException">The data is invalid, the active domain has zero width, or a knot inside it has multiplicity above the degree.</exception>
    public static BSplineCurve CreateUnclamped(
        int degree,
        ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knots,
        ReadOnlySpan<double> weights = default) =>
        new(degree, controlPoints, knots, weights, requireClamped: false);

    /// <summary>Creates a curve from a control net that can have unclamped ends and interior breaks.</summary>
    /// <param name="degree">The polynomial degree, at least one and less than the control point count.</param>
    /// <param name="controlPoints">Finite Cartesian control point coordinates.</param>
    /// <param name="knots">Finite, nondecreasing expanded knots, each with multiplicity at most degree plus one.</param>
    /// <param name="weights">One positive finite weight per control point, or empty for a polynomial curve.</param>
    /// <remarks>At a full-multiplicity interior knot the left and right positions may differ.</remarks>
    /// <exception cref="ArgumentException">The data is invalid or the active domain has zero width.</exception>
    public static BSplineCurve FromControlNet(
        int degree,
        ReadOnlySpan<Point3d> controlPoints,
        ReadOnlySpan<double> knots,
        ReadOnlySpan<double> weights = default) =>
        new(degree, controlPoints, knots, weights, requireClamped: false, allowBreaks: true);

    /// <summary>Gets the polynomial degree.</summary>
    public int Degree { get; }

    /// <summary>Gets whether both outer knots occur degree plus one times.</summary>
    public bool IsClamped => _knots[0] == DomainStart && _knots[^1] == DomainEnd;

    /// <summary>Gets the Cartesian control polygon.</summary>
    public ReadOnlySpan<Point3d> ControlPoints => _controlPoints;

    /// <summary>Gets the expanded nondecreasing knot vector.</summary>
    public ReadOnlySpan<double> Knots => _knots;

    /// <summary>Lists the knots whose multiplicity is at least the degree, in knot order.</summary>
    /// <param name="start">The excluded lower endpoint of the search interval.</param>
    /// <param name="end">The excluded upper endpoint of the search interval.</param>
    /// <returns>One parameter per joint strictly between the two endpoints.</returns>
    public double[] GetJointParameters(double start, double end) => SplineBasis.FindJoints(_knots, Degree, start, end);

    /// <summary>Gets the rational weights, or an empty span for a polynomial curve.</summary>
    public ReadOnlySpan<double> Weights => _weights;

    /// <summary>Gets the inclusive start of the parameter domain.</summary>
    public double DomainStart => _knots[Degree];

    /// <summary>Gets the inclusive end of the parameter domain.</summary>
    public double DomainEnd => _knots[_controlPoints.Length];

    /// <summary>Gets the Greville abscissa of a control point.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside the control polygon.</exception>
    public double GetGrevilleAbscissa(int controlPointIndex)
    {
        if ((uint)controlPointIndex >= _controlPoints.Length)
            throw new ArgumentOutOfRangeException(nameof(controlPointIndex));
        return SplineKnots.Average(_knots.AsSpan(controlPointIndex + 1, Degree));
    }

    /// <summary>
    /// Evaluates the Cartesian position at a parameter in the closed domain.
    /// At an interior knot the position comes from the span to the right.
    /// </summary>
    /// <param name="parameter">A finite parameter in the closed domain.</param>
    /// <returns>The point on the curve.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite or outside the domain.</exception>
    /// <exception cref="ArithmeticException">The position could not be computed as a finite double-precision point.</exception>
    public Point3d Evaluate(double parameter) => EvaluateCore(parameter, includeDerivative: false).Point;

    /// <summary>Evaluates the position from the chosen span at an interior knot.</summary>
    /// <param name="parameter">A finite parameter in the closed domain.</param>
    /// <param name="side">The side at an interior knot. A domain endpoint always uses its in-domain span.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the domain or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">The position could not be computed as a finite double-precision point.</exception>
    public Point3d Evaluate(double parameter, SplineKnotSide side) =>
        EvaluateCore(parameter, includeDerivative: false, side).Point;

    /// <summary>
    /// Evaluates the Cartesian position and its first derivative with respect to the parameter.
    /// At an interior knot the derivative comes from the span to the right.
    /// At the end of the domain it comes from the span to the left.
    /// </summary>
    /// <param name="parameter">A finite parameter in the closed domain.</param>
    /// <returns>The point and the unnormalized derivative.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite or outside the domain.</exception>
    /// <exception cref="ArithmeticException">The point or derivative could not be computed as a finite double-precision value.</exception>
    public (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter) =>
        EvaluateCore(parameter, includeDerivative: true);

    /// <summary>Evaluates the point and first derivative from the chosen span at an interior knot.</summary>
    /// <param name="parameter">A finite parameter in the closed domain.</param>
    /// <param name="side">The side at an interior knot. A domain endpoint always uses its in-domain span.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the domain or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">The point or derivative could not be computed as a finite double-precision value.</exception>
    public (Point3d Point, Vector3d Derivative) EvaluateWithDerivative(double parameter, SplineKnotSide side) =>
        EvaluateCore(parameter, includeDerivative: true, side);

    /// <summary>Evaluates the position using the end-span polynomial or rational function beyond either end.</summary>
    /// <param name="parameter">A finite parameter, including values outside the active knot interval.</param>
    /// <param name="side">The evaluation side at an interior knot.</param>
    /// <returns>The position on the curve or its end-span continuation.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">The continued weight vanishes or evaluation exceeds the finite range.</exception>
    public Point3d EvaluateExtrapolated(double parameter, SplineKnotSide side = SplineKnotSide.Right) =>
        EvaluateCore(parameter, includeDerivative: false, side, extrapolate: true).Point;

    /// <summary>Evaluates a point and first derivative using the end-span continuation beyond either end.</summary>
    /// <param name="parameter">A finite parameter, including values outside the active knot interval.</param>
    /// <param name="side">The evaluation side at an interior knot.</param>
    /// <returns>The position and its derivative with respect to the original parameter.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">The continued weight vanishes or evaluation exceeds the finite range.</exception>
    public (Point3d Point, Vector3d Derivative) EvaluateExtrapolatedWithDerivative(double parameter,
        SplineKnotSide side = SplineKnotSide.Right) => EvaluateCore(parameter, includeDerivative: true, side, extrapolate: true);

    private (Point3d Point, Vector3d Derivative) EvaluateCore(
        double parameter, bool includeDerivative, SplineKnotSide side = SplineKnotSide.Right, bool extrapolate = false)
    {
        var outside = parameter < DomainStart || parameter > DomainEnd;
        if (!double.IsFinite(parameter) || outside && !extrapolate)
            throw new ArgumentOutOfRangeException(nameof(parameter));
        if (side is not (SplineKnotSide.Left or SplineKnotSide.Right))
            throw new ArgumentOutOfRangeException(nameof(side));

        var count = Degree + 1;
        Span<double> basis = count <= 64 ? stackalloc double[count] : new double[count];
        Span<double> derivative = includeDerivative
            ? count <= 64 ? stackalloc double[count] : new double[count]
            : Span<double>.Empty;

        var span = SplineBasis.FindSpan(_knots, Degree, Math.Clamp(parameter, DomainStart, DomainEnd), side);
        var firstPoint = SplineBasis.EvaluateOnSpan(_knots, parameter, basis, derivative, span);
        var origin = _controlPoints[firstPoint];
        // A stationary span should contribute exactly zero to geometric measurements.
        var stationary = _controlPoints.AsSpan(firstPoint + 1, count - 1).IndexOfAnyExcept(origin) < 0;
        if (stationary && !outside)
            return (origin, default);
        if (_weights.Length != 0)
            Rationalize(basis, derivative, _weights.AsSpan(firstPoint, count));
        if (outside)
        {
            var offset = default(Vector3d);
            var tangent = default(Vector3d);
            for (var index = 1; index < count; index++)
            {
                var relative = _controlPoints[firstPoint + index].OffsetFrom(origin);
                if (basis[index] != 0)
                    offset = offset.Add(relative.Scale(basis[index]));
                if (includeDerivative && derivative[index] != 0)
                    tangent = tangent.Add(relative.Scale(derivative[index]));
            }
            var continued = origin.Along(offset, 1);
            return continued.IsFinite && tangent.IsFinite ? (continued, tangent) :
                throw new ArithmeticException("Curve extrapolation exceeded the finite double-precision range.");
        }

        double x = 0, y = 0, z = 0;
        double dx = 0, dy = 0, dz = 0;
        double minX = origin.X, minY = origin.Y, minZ = origin.Z;
        double maxX = origin.X, maxY = origin.Y, maxZ = origin.Z;
        for (var index = 0; index < count; index++)
        {
            var point = _controlPoints[firstPoint + index];
            x += basis[index] * point.X;
            y += basis[index] * point.Y;
            z += basis[index] * point.Z;
            minX = Math.Min(minX, point.X);
            minY = Math.Min(minY, point.Y);
            minZ = Math.Min(minZ, point.Z);
            maxX = Math.Max(maxX, point.X);
            maxY = Math.Max(maxY, point.Y);
            maxZ = Math.Max(maxZ, point.Z);
            if (includeDerivative && derivative[index] != 0)
            {
                // The derivative coefficients sum to zero. Relative coordinates
                // preserve small derivatives when the control polygon is far from the origin.
                dx += derivative[index] * (point.X - origin.X);
                dy += derivative[index] * (point.Y - origin.Y);
                dz += derivative[index] * (point.Z - origin.Z);
            }
        }

        var position = new Point3d(x, y, z);
        var velocity = new Vector3d(dx, dy, dz);
        if (!position.IsFinite || !velocity.IsFinite)
            throw new ArithmeticException("Curve evaluation exceeded the finite double-precision range.");

        // The positive basis stays within the control hull. Enforce this
        // after summation so a constant UV coordinate stays on its trim edge.
        position = new(Math.Clamp(x, minX, maxX), Math.Clamp(y, minY, maxY), Math.Clamp(z, minZ, maxZ));
        return (position, velocity);
    }

    private int CountKnotCopies(double parameter, int span) => SplineKnots.CountCopiesEndingAt(_knots, parameter, span);

    private static void Rationalize(Span<double> basis, Span<double> derivative, ReadOnlySpan<double> weights)
    {
        // A common scale cancels in the rational basis and avoids overflow
        // when every weight has a large magnitude.
        var scale = 0.0;
        foreach (var weight in weights)
            scale = Math.Max(scale, weight);

        var denominator = 0.0;
        for (var index = 0; index < basis.Length; index++)
        {
            basis[index] *= weights[index] / scale;
            denominator += basis[index];
        }

        if (denominator == 0 || !double.IsFinite(denominator))
            throw new ArithmeticException("The rational basis denominator is zero or exceeds the finite range.");

        var denominatorDerivative = 0.0;
        for (var index = 0; index < derivative.Length; index++)
        {
            derivative[index] *= weights[index] / scale;
            denominatorDerivative += derivative[index];
        }

        for (var index = 0; index < basis.Length; index++)
            basis[index] /= denominator;

        for (var index = 0; index < derivative.Length; index++)
            derivative[index] = (derivative[index] - denominatorDerivative * basis[index]) / denominator;
    }
}
