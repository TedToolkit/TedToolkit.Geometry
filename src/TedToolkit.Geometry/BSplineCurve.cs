// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted to C# from SMLib's SmNurbsCrv.cpp (sm_BasisDerivs, sm_CrvRationalBasisDerivs,
// sm_CrvDerivs) and NL_BasisBasic.cpp (N_BasisFindSpan), v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>
/// An immutable, clamped, non-periodic B-spline curve in three dimensions.
/// Providing weights gives a rational B-spline (NURBS).
/// </summary>
public sealed class BSplineCurve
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

        SplineBasis.ValidateKnots(knots, degree, controlPoints.Length, nameof(knots));
        Degree = degree;
        _controlPoints = controlPoints.ToArray();
        _knots = knots.ToArray();
        _weights = weights.ToArray();
    }

    /// <summary>Gets the polynomial degree.</summary>
    public int Degree { get; }

    /// <summary>Gets the inclusive start of the parameter domain.</summary>
    public double DomainStart => _knots[Degree];

    /// <summary>Gets the inclusive end of the parameter domain.</summary>
    public double DomainEnd => _knots[_controlPoints.Length];

    /// <summary>
    /// Evaluates the Cartesian position at a parameter in the closed domain.
    /// </summary>
    /// <param name="parameter">A finite parameter in the closed domain.</param>
    /// <returns>The point on the curve.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is nonfinite or outside the domain.</exception>
    /// <exception cref="ArithmeticException">The position could not be computed as a finite double-precision point.</exception>
    public Point3d Evaluate(double parameter) => EvaluateCore(parameter, includeDerivative: false).Point;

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

    private (Point3d Point, Vector3d Derivative) EvaluateCore(double parameter, bool includeDerivative)
    {
        if (!(parameter >= DomainStart && parameter <= DomainEnd))
            throw new ArgumentOutOfRangeException(nameof(parameter));

        var count = Degree + 1;
        Span<double> basis = count <= 64 ? stackalloc double[count] : new double[count];
        Span<double> derivative = includeDerivative
            ? count <= 64 ? stackalloc double[count] : new double[count]
            : Span<double>.Empty;

        var firstPoint = SplineBasis.Evaluate(_knots, parameter, basis, derivative);
        if (_weights.Length != 0)
            Rationalize(basis, derivative, _weights.AsSpan(firstPoint, count));

        double x = 0, y = 0, z = 0;
        double dx = 0, dy = 0, dz = 0;
        var origin = _controlPoints[firstPoint];
        for (var index = 0; index < count; index++)
        {
            var point = _controlPoints[firstPoint + index];
            x += basis[index] * point.X;
            y += basis[index] * point.Y;
            z += basis[index] * point.Z;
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

        return (position, velocity);
    }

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

        if (denominator == 0)
            throw new ArithmeticException("The rational basis denominator underflowed.");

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
