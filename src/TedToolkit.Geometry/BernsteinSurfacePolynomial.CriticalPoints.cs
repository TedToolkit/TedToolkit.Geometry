// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Hessian and gradient winding tests in ssi/src/trace2d.rs.

namespace TedToolkit.Geometry;

/// <summary>Describes what the coefficient and winding tests establish about a cell's critical points.</summary>
public enum BernsteinCriticalPointKind
{
    /// <summary>The tests cannot determine the critical points.</summary>
    Unresolved,
    /// <summary>The cell has no critical point.</summary>
    None,
    /// <summary>The cell has one nondegenerate minimum.</summary>
    Minimum,
    /// <summary>The cell has one nondegenerate maximum.</summary>
    Maximum,
    /// <summary>The cell has one nondegenerate saddle.</summary>
    Saddle,
}

/// <summary>A critical point in unit cell coordinates, with the second derivatives of the original polynomial there.</summary>
/// <param name="Parameters">The location on the unit square.</param>
/// <param name="UU">The second derivative in U.</param>
/// <param name="UV">The mixed second derivative.</param>
/// <param name="VV">The second derivative in V.</param>
public readonly record struct BernsteinSurfaceCriticalPoint(Point2d Parameters, double UU, double UV, double VV);

public sealed partial class BernsteinSurfacePolynomial
{
    /// <summary>Classifies a possible critical point on the closed unit square.</summary>
    /// <param name="point">The position and Hessian for a minimum, maximum or saddle.</param>
    /// <param name="coefficientScale">The positive finite size of the terms of the polynomial before cancellation.</param>
    /// <returns>The established classification, or unresolved when the determinant or winding cannot be established.</returns>
    /// <remarks>
    /// A sign-definite Hessian determinant fixes the index of every critical point. The winding of the gradient
    /// counts the indices. A slightly grown square is used when the gradient vanishes on the boundary.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The coefficient scale is invalid.</exception>
    public BernsteinCriticalPointKind ClassifyCriticalPoint(out BernsteinSurfaceCriticalPoint point, double coefficientScale = 1)
    {
        if (!(coefficientScale > 0 && double.IsFinite(coefficientScale)))
            throw new ArgumentOutOfRangeException(nameof(coefficientScale));
        point = default;
        if (DegreeU < 1 || DegreeV < 1 || 2 * DegreeU - 2 > MaximumDegree || 2 * DegreeV - 2 > MaximumDegree)
            return BernsteinCriticalPointKind.Unresolved;
        try
        {
            var kind = ClassifyOnSquare(coefficientScale, out point);
            if (kind is { } inside)
                return inside;

            const double extension = 1d / 24;
            var grown = ExtendUnitSquare(extension);
            kind = grown.ClassifyOnSquare(coefficientScale, out var other);
            if (kind is null or BernsteinCriticalPointKind.Unresolved)
                return BernsteinCriticalPointKind.Unresolved;
            if (kind == BernsteinCriticalPointKind.None)
                return BernsteinCriticalPointKind.None;
            var uv = new Point2d((1 + 2 * extension) * other.Parameters.X - extension,
                (1 + 2 * extension) * other.Parameters.Y - extension);
            if (!new Bounds2d(0, 0, 1, 1).Contains(uv, 1e-9))
                return BernsteinCriticalPointKind.None;
            uv = new(Math.Clamp(uv.X, 0, 1), Math.Clamp(uv.Y, 0, 1));
            point = ReadHessian().At(uv);
            return kind.Value;
        }
        catch (ArithmeticException)
        {
            point = default;
            return BernsteinCriticalPointKind.Unresolved;
        }
    }

    private BernsteinCriticalPointKind? ClassifyOnSquare(double scale, out BernsteinSurfaceCriticalPoint point)
    {
        point = default;
        var su = Differentiate(SurfaceParameterAxis.U);
        var sv = Differentiate(SurfaceParameterAxis.V);
        var hessian = ReadHessian(su, sv);
        var band = 1e-12 * scale;
        var floor = band * (2 * hessian.Magnitude + band);
        var positive = false;
        var negative = false;
        foreach (var (u, v) in new Point2d[] { new(0, 0), new(0, 1), new(1, 0), new(1, 1), new(.5, .5) })
        {
            var h = hessian.At(new(u, v));
            var det = h.UU * h.VV - h.UV * h.UV;
            positive |= det > floor;
            negative |= det < -floor;
        }
        if (positive && negative)
            return BernsteinCriticalPointKind.Unresolved;

        var determinant = hessian.Determinant();
        var (min, max) = determinant.CoefficientBounds;
        var clear = Math.Max(1e-12 * Math.Max(Math.Abs(min), Math.Abs(max)), floor);
        var index = min > clear ? 1 : max < -clear ? -1 : 0;
        if (index == 0)
            return BernsteinCriticalPointKind.Unresolved;
        var winding = GradientWinding(su, sv, 1e-13 * scale);
        if (winding is null)
            return null;
        if (winding.Value == 0)
            return BernsteinCriticalPointKind.None;
        if (winding.Value != index)
            return BernsteinCriticalPointKind.Unresolved;

        foreach (var seed in new Point2d[] { new(.5, .5), new(.25, .25), new(.75, .25), new(.25, .75), new(.75, .75) })
            if (TryNewton(seed, out point))
                return index < 0 ? BernsteinCriticalPointKind.Saddle :
                    point.UU > 0 ? BernsteinCriticalPointKind.Minimum : BernsteinCriticalPointKind.Maximum;
        return BernsteinCriticalPointKind.Unresolved;

        bool TryNewton(Point2d uv, out BernsteinSurfaceCriticalPoint critical)
        {
            critical = default;
            for (var i = 0; i < 60; i++)
            {
                var a = su.EvaluateContinued(uv.X, uv.Y);
                var b = sv.EvaluateContinued(uv.X, uv.Y);
                var h = hessian.At(uv);
                var det = h.UU * h.VV - h.UV * h.UV;
                var u = (h.VV * a - h.UV * b) / det;
                var v = (h.UU * b - h.UV * a) / det;
                uv = new(uv.X - u, uv.Y - v);
                if (!(uv.X is >= -.5 and <= 1.5 && uv.Y is >= -.5 and <= 1.5))
                    return false;
                if (Math.Max(Math.Abs(u), Math.Abs(v)) <= 4 * (Math.BitIncrement(1d) - 1))
                    break;
            }
            if (!new Bounds2d(0, 0, 1, 1).Contains(uv, 1e-9))
                return false;
            uv = new(Math.Clamp(uv.X, 0, 1), Math.Clamp(uv.Y, 0, 1));
            var residual = Math.Max(Math.Abs(su.Evaluate(uv.X, uv.Y)), Math.Abs(sv.Evaluate(uv.X, uv.Y)));
            var allowance = Math.Max(1e-12 * scale, hessian.Magnitude * 2e-9);
            if (!(residual <= allowance))
                return false;
            critical = hessian.At(uv);
            return true;
        }
    }

    private Hessian ReadHessian() => ReadHessian(Differentiate(SurfaceParameterAxis.U), Differentiate(SurfaceParameterAxis.V));

    private Hessian ReadHessian(BernsteinSurfacePolynomial su, BernsteinSurfacePolynomial sv) => new(
        DegreeU >= 2 ? su.Differentiate(SurfaceParameterAxis.U) : null,
        su.Differentiate(SurfaceParameterAxis.V),
        DegreeV >= 2 ? sv.Differentiate(SurfaceParameterAxis.V) : null);

    private static int? GradientWinding(BernsteinSurfacePolynomial su, BernsteinSurfacePolynomial sv, double floor)
    {
        var clear = Math.Max(1e-10 * Math.Max(su.MaximumAbsoluteCoefficient, sv.MaximumAbsoluteCoefficient), floor);
        var angle = 0d;
        var budget = 20_000;
        if (!Accumulate(SurfaceParameterAxis.V, 0, 1) || !Accumulate(SurfaceParameterAxis.U, 1, 1) ||
            !Accumulate(SurfaceParameterAxis.V, 1, -1) || !Accumulate(SurfaceParameterAxis.U, 0, -1))
            return null;
        var turns = angle / Math.Tau;
        var rounded = Math.Round(turns);
        return Math.Abs(turns - rounded) < 1e-3 ? (int)rounded : null;

        bool Accumulate(SurfaceParameterAxis axis, double parameter, double sense)
        {
            var u = su.GetIsoparametricCoefficients(axis, parameter);
            var v = sv.GetIsoparametricCoefficients(axis, parameter);
            if (Turn(u, v, clear, 0, ref budget) is not { } increment)
                return false;
            angle += sense * increment;
            return true;
        }
    }

    private static double? Turn(double[] u, double[] v, double clear, int depth, ref int budget)
    {
        if (--budget < 0)
            return null;
        if (HasStrictSign(u, clear) || HasStrictSign(v, clear))
        {
            var scale = Math.Max(Math.Max(Math.Abs(u[0]), Math.Abs(v[0])), Math.Max(Math.Abs(u[^1]), Math.Abs(v[^1])));
            var a = new Vector2d(u[0] / scale, v[0] / scale);
            var b = new Vector2d(u[^1] / scale, v[^1] / scale);
            return Math.Atan2(a.X * b.Y - a.Y * b.X, a.X * b.X + a.Y * b.Y);
        }
        if (depth >= 40)
            return null;
        var (u0, u1) = Bezier.BisectBernsteinInPlace(u);
        var (v0, v1) = Bezier.BisectBernsteinInPlace(v);
        if (Turn(u0, v0, clear, depth + 1, ref budget) is not { } before ||
            Turn(u1, v1, clear, depth + 1, ref budget) is not { } after)
            return null;
        return before + after;
    }

    private static bool HasStrictSign(ReadOnlySpan<double> values, double clear)
    {
        var first = values[0];
        if (Math.Abs(first) <= clear)
            return false;
        var sense = Math.CopySign(1, first);
        foreach (var value in values[1..])
            if (!(sense * value > clear))
                return false;
        return true;
    }

    private readonly record struct Hessian(BernsteinSurfacePolynomial? UU, BernsteinSurfacePolynomial UV, BernsteinSurfacePolynomial? VV)
    {
        internal double Magnitude => Math.Max(UV.MaximumAbsoluteCoefficient,
            Math.Max(UU?.MaximumAbsoluteCoefficient ?? 0, VV?.MaximumAbsoluteCoefficient ?? 0));

        internal BernsteinSurfaceCriticalPoint At(Point2d point) => new(point,
            UU?.EvaluateContinued(point.X, point.Y) ?? 0, UV.EvaluateContinued(point.X, point.Y),
            VV?.EvaluateContinued(point.X, point.Y) ?? 0);

        internal BernsteinSurfacePolynomial Determinant()
        {
            var square = UV.Multiply(UV);
            return UU is null || VV is null ? square.Scale(-1) : UU.Multiply(VV).Subtract(square);
        }
    }
}
