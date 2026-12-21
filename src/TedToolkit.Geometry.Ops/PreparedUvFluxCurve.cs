// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/pcurve.rs::FluxPcurve.

namespace TedToolkit.Geometry.Ops;

/// <summary>A portable UV curve converted once for repeated surface flux queries.</summary>
public sealed class PreparedUvFluxCurve
{
    private readonly ICurve2d _curve;

    internal PreparedUvFluxCurve(ICurve2d curve) => _curve = curve;

    /// <summary>Returns the native flux integration intervals in the original parameter chart.</summary>
    public ParameterInterval[] GetIntervals() => _curve.GetFluxIntervals();

    /// <summary>Evaluates the point and first derivative at a finite active parameter.</summary>
    /// <param name="parameter">The original curve parameter.</param>
    /// <param name="point">The finite UV point on success.</param>
    /// <param name="derivative">The finite derivative in the original parameter units on success.</param>
    /// <returns>True when both evaluations are defined. Beyond the active range's rounding allowance or at an undefined projection the result is false.</returns>
    public bool TryEvaluateFirst(double parameter, out Point2d point, out Vector2d derivative)
    {
        point = default;
        derivative = default;
        var lower = _curve.DomainStart;
        var upper = _curve.DomainEnd;
        var slack = 8 * (Math.BitIncrement(1d) - 1d) * Math.Max(1, Math.Max(Math.Abs(lower), Math.Abs(upper)));
        if (!(double.IsFinite(parameter) && lower - slack <= parameter && parameter <= upper + slack))
            return false;
        try
        {
            if (_curve is BSplineCurve2d { Degree: 0 } or HomogeneousBSplineCurve2d { Degree: 0 })
                return false;
            var value = parameter >= lower && parameter <= upper ? _curve.EvaluateWithDerivative(parameter) : _curve switch
            {
                BSplineCurve2d spline => ReadLocalJet(spline.Knots, spline.Degree, spline.ControlPoints, [], parameter),
                HomogeneousBSplineCurve2d spline => ReadLocalJet(spline.Knots, spline.Degree, [], spline.ControlPoints, parameter),
                _ => throw new NotSupportedException("A boundary flux jet requires a spline."),
            };
            if (!(double.IsFinite(value.Point.X) && double.IsFinite(value.Point.Y) &&
                  double.IsFinite(value.Derivative.X) && double.IsFinite(value.Derivative.Y)))
                return false;
            (point, derivative) = value;
            return true;
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return false;
        }
    }

    private static (Point2d Point, Vector2d Derivative) ReadLocalJet(ReadOnlySpan<double> knots, int degree,
        ReadOnlySpan<Point2d> polynomial, ReadOnlySpan<HomogeneousPoint2d> rational, double parameter)
    {
        // Native eval_d1 checks the domain with a rounding allowance and evaluates the original
        // parameter against the local support knots. A clamped endpoint can have zero weight there.
        var count = polynomial.IsEmpty ? rational.Length : polynomial.Length;
        var before = parameter < knots[degree];
        var span = before ? degree : count - 1;
        while (span > degree && !(knots[span] < knots[span + 1]))
            span--;
        var side = before ? SplineKnotSide.Right : SplineKnotSide.Left;
        Span<double> basis = stackalloc double[2];
        var x = 0d;
        var y = 0d;
        var weight = 0d;
        var dx = 0d;
        var dy = 0d;
        var dw = 0d;
        for (var i = span - degree; i <= span; i++)
        {
            SplineKnots.EvaluateLocalBasisDerivatives(knots.Slice(i, degree + 2), parameter, basis, side);
            var control = polynomial.IsEmpty ? rational[i] : new HomogeneousPoint2d(new(polynomial[i].X, polynomial[i].Y), 1);
            x += basis[0] * control.Numerator.X;
            y += basis[0] * control.Numerator.Y;
            weight += basis[0] * control.Weight;
            dx += basis[1] * control.Numerator.X;
            dy += basis[1] * control.Numerator.Y;
            dw += basis[1] * control.Weight;
        }
        var u = x / weight;
        var v = y / weight;
        return (new(u, v), new((dx - dw * u) / weight, (dy - dw * v) / weight));
    }
}
