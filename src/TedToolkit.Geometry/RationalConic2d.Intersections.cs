// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the implicit conic and intersection routines in SolidCore's curve/conic.rs. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>The coefficients of a planar equation of degree at most two.</summary>
/// <param name="XX">The coefficient of x squared.</param>
/// <param name="XY">The coefficient of x times y.</param>
/// <param name="YY">The coefficient of y squared.</param>
/// <param name="X">The coefficient of x.</param>
/// <param name="Y">The coefficient of y.</param>
/// <param name="Constant">The constant term.</param>
public readonly record struct ConicEquation2d(double XX, double XY, double YY, double X, double Y, double Constant)
{
    /// <summary>Evaluates the polynomial at a point.</summary>
    public double Evaluate(Point2d point) =>
        (XX * point.X + XY * point.Y + X) * point.X + (YY * point.Y + Y) * point.Y + Constant;

    internal bool IsFinite => double.IsFinite(XX) && double.IsFinite(XY) && double.IsFinite(YY) &&
        double.IsFinite(X) && double.IsFinite(Y) && double.IsFinite(Constant);
}

/// <summary>One isolated intersection of two planar conics.</summary>
/// <param name="Parameter">The parameter on the first conic.</param>
/// <param name="OtherParameter">The parameter on the second conic.</param>
/// <param name="Distance">The distance between the two evaluated positions.</param>
public readonly record struct RationalConicIntersection(double Parameter, double OtherParameter, double Distance);

public sealed partial class RationalConic2d
{
    /// <summary>Returns the implicit equation in the placed curve's planar coordinates.</summary>
    /// <exception cref="InvalidOperationException">An ellipse or hyperbola has a zero semiaxis.</exception>
    /// <exception cref="ArithmeticException">The equation cannot be represented with finite coefficients.</exception>
    public ConicEquation2d GetImplicitEquation()
    {
        var local = Kind switch
        {
            RationalConicKind.Ellipse => new ConicEquation2d(InverseSquare(A), 0, InverseSquare(B), 0, 0, -1),
            RationalConicKind.Hyperbola => new ConicEquation2d(InverseSquare(A), 0, -InverseSquare(B), 0, 0, -1),
            RationalConicKind.Parabola => new ConicEquation2d(0, 0, 1, -4 * A, 0, 0),
            _ when A == 0 => new ConicEquation2d(0, 0, 0, 0, 1, 0),
            _ => new ConicEquation2d(0, 0, 0, 0, -1 / A, 1),
        };
        var ss = _sine * _sine;
        var cc = _cosine * _cosine;
        var sc = _sine * _cosine;
        var xx = local.XX * cc + local.YY * ss;
        var xy = local.XX * (2 * sc) - local.YY * (2 * sc);
        var yy = local.XX * ss + local.YY * cc;
        var x = local.X * _cosine - local.Y * _sine;
        var y = local.X * _sine + local.Y * _cosine;
        var ox = -Origin.X;
        var oy = -Origin.Y;
        var result = new ConicEquation2d(xx, xy, yy,
            xx * ox * 2 + xy * oy + x, xy * ox + yy * oy * 2 + y,
            (xx * ox + xy * oy + x) * ox + (yy * oy + y) * oy + local.Constant);
        if (!result.IsFinite)
            throw new ArithmeticException("The implicit conic equation exceeds the finite range.");
        return result;
    }

    /// <summary>Finds intersection parameters with an equation expressed in this conic's natural frame.</summary>
    /// <param name="equation">The coefficients measured in the untranslated, unrotated conic frame.</param>
    /// <returns>Isolated solutions in the conic's natural interval.</returns>
    /// <exception cref="ArgumentException">The equation has a nonfinite coefficient.</exception>
    /// <exception cref="ArithmeticException">The substituted polynomial exceeds the finite range.</exception>
    public double[] IntersectLocalEquation(ConicEquation2d equation)
    {
        if (!equation.IsFinite)
            throw new ArgumentException("The conic equation coefficients must be finite.", nameof(equation));
        var result = new List<double>(4);
        Span<double> polynomial = stackalloc double[5];
        Span<double> roots = stackalloc double[4];
        var domain = Domain;
        var sides = Kind == RationalConicKind.Ellipse ? 2 : 1;
        for (var side = 0; side < sides; side++)
        {
            var left = side == 1;
            Substitute(equation, left ? -A : A, left ? -B : B, polynomial);
            foreach (var coefficient in polynomial)
                if (!double.IsFinite(coefficient))
                    throw new ArithmeticException("The conic intersection polynomial exceeds the finite range.");
            var count = PolynomialRoots.Solve(polynomial, roots, EffectiveZero);
            foreach (var root in roots[..count])
            {
                if (Kind == RationalConicKind.Ellipse)
                {
                    if (Math.Abs(root) <= 1 + EffectiveZero && (!left || Math.Abs(root) < 1))
                        result.Add(left ? root + 2 : Math.Clamp(root, -1, 1));
                }
                else
                {
                    var value = Kind == RationalConicKind.Hyperbola && Math.Abs(root) < 1 + RootTolerance
                        ? domain.Clamp(root) : root;
                    if (domain.Contains(value))
                        result.Add(value);
                }
            }
        }
        return [.. result];
    }

    /// <summary>Finds isolated intersections of this conic and another placed planar conic.</summary>
    /// <param name="other">The other conic in the same plane.</param>
    /// <param name="distanceTolerance">The nonnegative finite gap allowed between recovered points.</param>
    /// <returns>The original parameters on both conics and the gap at each intersection.</returns>
    /// <exception cref="ArgumentException">The conic or distance tolerance is invalid.</exception>
    /// <exception cref="InvalidOperationException">The other conic's implicit equation is undefined.</exception>
    /// <exception cref="ArithmeticException">An equation, parameter, or position exceeds the finite range.</exception>
    public RationalConicIntersection[] Intersect(RationalConic2d other, double distanceTolerance = 1e-5)
    {
        ArgumentNullException.ThrowIfNull(other);
        if (!(distanceTolerance >= 0 && double.IsFinite(distanceTolerance)))
            throw new ArgumentOutOfRangeException(nameof(distanceTolerance));
        var origin = other.Origin.OffsetFrom(Origin).Rotate(-RotationRadians);
        var local = new RationalConic2d(other.Kind, other.A, other.B, new(origin.X, origin.Y),
            other.RotationRadians - RotationRadians);
        var parameters = IntersectLocalEquation(local.GetImplicitEquation());
        var result = new List<RationalConicIntersection>(parameters.Length);
        foreach (var parameter in parameters)
        {
            var point = Evaluate(parameter);
            if (!other.TryInvertPoint(point, out var opposite))
                continue;
            var offset = other.Evaluate(opposite).OffsetFrom(point);
            var gap = double.Hypot(offset.X, offset.Y);
            if (gap <= distanceTolerance)
                result.Add(new(parameter, opposite, gap));
        }
        return [.. result];
    }

    /// <summary>Finds the parameter of a point on the conic using the native scaled distance tolerance.</summary>
    /// <param name="point">The point to invert in placed coordinates.</param>
    /// <param name="parameter">A parameter on success, otherwise zero.</param>
    /// <returns>Whether a recovered parameter evaluates close enough to the input point.</returns>
    public bool TryInvertPoint(Point2d point, out double parameter)
    {
        parameter = 0;
        if (!point.IsFinite)
            return false;
        var local = point.OffsetFrom(Origin).Rotate(-RotationRadians);
        switch (Kind)
        {
            case RationalConicKind.Ellipse:
            {
                var roots = PolynomialRoots.SolveQuadratic(local.Y, -2 * B, local.Y, EffectiveZero);
                return (roots.Count > 0 && TryInvertRationalCandidate(point, local.X, roots.First, out parameter)) ||
                    (roots.Count > 1 && TryInvertRationalCandidate(point, local.X, roots.Second, out parameter));
            }
            case RationalConicKind.Hyperbola:
            {
                var roots = PolynomialRoots.SolveQuadratic(-local.Y, 2 * B, local.Y, EffectiveZero);
                return (roots.Count > 0 && TryInvertRationalCandidate(point, local.X, roots.First, out parameter)) ||
                    (roots.Count > 1 && TryInvertRationalCandidate(point, local.X, roots.Second, out parameter));
            }
            case RationalConicKind.Parabola:
                return TryConfirmParameter(point, local.Y * .5 / A, out parameter);
            default:
                return TryConfirmParameter(point, local.X, out parameter);
        }
    }

    private bool TryInvertRationalCandidate(Point2d point, double localX, double root, out double parameter)
    {
        parameter = 0;
        if (Kind == RationalConicKind.Hyperbola)
            return Math.Abs(root) <= 1.0001 && TryConfirmParameter(point, Domain.Clamp(root), out parameter);
        if (!(Math.Abs(root) <= 1 + EffectiveZero))
            return false;
        var right = Math.Clamp(root, -1, 1);
        return TryConfirmParameter(point, (localX < 0) != (A < 0) ? 2 - right : right, out parameter);
    }

    private bool TryConfirmParameter(Point2d point, double candidate, out double parameter)
    {
        parameter = 0;
        if (!double.IsFinite(candidate))
            return false;
        try
        {
            var evaluated = Evaluate(candidate);
            if (!point.IsWithinDistanceOf(evaluated, RootTolerance * (1 + evaluated.OffsetFrom(default).MaximumMagnitude)))
                return false;
        }
        catch (ArithmeticException)
        {
            return false;
        }
        parameter = candidate;
        return true;
    }

    private static double InverseSquare(double value)
    {
        if (value == 0)
            throw new InvalidOperationException("Both semiaxes must be nonzero for an implicit ellipse or hyperbola.");
        var inverse = 1 / value;
        var square = inverse * inverse;
        if (!(square > 0 && double.IsFinite(square)))
            throw new ArithmeticException("The implicit semiaxis coefficient exceeds the finite range.");
        return square;
    }

    private void Substitute(ConicEquation2d equation, double a, double b, Span<double> polynomial)
    {
        var (xx, xy, yy, x, y, constant) = equation;
        var aa = xx * a * a;
        var bb = yy * b * b;
        var ab = xy * a * b;
        switch (Kind)
        {
            case RationalConicKind.Ellipse:
                (polynomial[0], polynomial[1], polynomial[2], polynomial[3], polynomial[4]) =
                    (aa + x * a + constant, 2 * (ab + y * b), 2 * (-aa + 2 * bb + constant),
                        2 * (-ab + y * b), aa - x * a + constant);
                break;
            case RationalConicKind.Hyperbola:
                (polynomial[0], polynomial[1], polynomial[2], polynomial[3], polynomial[4]) =
                    (aa + x * a + constant, 2 * (ab + y * b), 2 * (aa + 2 * bb - constant),
                        2 * (ab - y * b), aa - x * a + constant);
                break;
            case RationalConicKind.Parabola:
                // Substitution of x = a t² and y = 2 a t in ascending coefficient order.
                (polynomial[0], polynomial[1], polynomial[2], polynomial[3], polynomial[4]) =
                    (constant, 2 * y * a, 4 * (yy * a * a) + x * a, 2 * (xy * a * a), aa);
                break;
            default:
                (polynomial[0], polynomial[1], polynomial[2], polynomial[3], polynomial[4]) =
                    (yy * a * a + y * a + constant, xy * a + x, xx, 0, 0);
                break;
        }
    }
}
