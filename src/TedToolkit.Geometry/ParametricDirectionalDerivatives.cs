// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts smgu_DirectionalDerivs, smgu_2ndDirectionalDerivs, and smgu_VolDirectionalDerivs in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Applies the chain rule to supplied partial derivatives of parametric geometry.</summary>
public static class ParametricDirectionalDerivatives
{
    /// <summary>Evaluates up to three directional derivatives of a surface along a unit direction in UV space.</summary>
    /// <param name="evaluations">
    /// A rectangular grid with the position at index zero and partial D(i,j) at index i * (maximumVOrder + 1) + j.
    /// </param>
    /// <param name="maximumUOrder">The largest U derivative order stored in the grid.</param>
    /// <param name="maximumVOrder">The largest V derivative order stored in the grid.</param>
    /// <param name="direction">The direction in parameter space. Its magnitude is normalized when derivatives are available.</param>
    /// <param name="result">Derivatives through the smaller of the two input orders, capped at three.</param>
    /// <returns>False for an invalid grid, a zero or non-finite direction when derivatives are available, or a non-finite result.</returns>
    public static bool TryEvaluateSurface(ReadOnlySpan<Vector3d> evaluations, int maximumUOrder, int maximumVOrder,
        Vector2d direction, out DirectionalDerivatives3d result) =>
        TryEvaluateSurface(evaluations, maximumUOrder, maximumVOrder, direction, normalizeDirection: true, out result);

    internal static bool TryEvaluateSurface(ReadOnlySpan<Vector3d> evaluations, int maximumUOrder, int maximumVOrder,
        Vector2d direction, bool normalizeDirection, out DirectionalDerivatives3d result)
    {
        result = default;
        var width = (long)maximumVOrder + 1;
        if (maximumUOrder < 0 || maximumVOrder < 0 || ((long)maximumUOrder + 1) * width > evaluations.Length)
            return false;

        var order = Math.Min(maximumUOrder, maximumVOrder);
        var position = evaluations[0].AsPoint();
        Vector3d? first = null;
        Vector3d? second = null;
        Vector3d? third = null;
        if (order > 0)
        {
            var parameters = new Vector3d(direction.X, direction.Y, 0);
            if (normalizeDirection)
            {
                if (!parameters.TryNormalizeDirection(out var normalized))
                    return false;
                parameters = normalized;
            }

            var stride = (int)width;
            var u = parameters.X;
            var v = parameters.Y;
            first = SurfaceFirst(evaluations[stride], evaluations[1], u, v);
            if (order >= 2)
            {
                var parameter = new Vector2d(u, v);
                second = SurfaceSecond(evaluations[2 * stride], evaluations[stride + 1], evaluations[2], parameter, parameter);
            }
            if (order >= 3)
            {
                third = evaluations[3 * stride].Scale(u * u * u)
                    .Add(evaluations[2 * stride + 1].Scale(3 * u * u * v))
                    .Add(evaluations[stride + 2].Scale(3 * u * v * v))
                    .Add(evaluations[3].Scale(v * v * v));
            }
        }

        var value = new DirectionalDerivatives3d(position, first, second, third);
        if (!value.IsFinite)
            return false;
        result = value;
        return true;
    }

    /// <summary>Transforms a surface evaluation through second order by two directions of an affine parameter map.</summary>
    /// <param name="evaluations">A 3 by 3 grid with the position at index zero and partial D(i,j) at index 3 * i + j.</param>
    /// <param name="firstDirection">The UV change per unit of the first new parameter.</param>
    /// <param name="secondDirection">The UV change per unit of the second new parameter.</param>
    /// <param name="result">The point, two first derivatives, and three symmetric Hessian entries in the new parameters.</param>
    /// <returns>False for an undersized grid, invalid directions, or a non-finite result.</returns>
    /// <remarks>Each direction retains its magnitude. Zero and linearly dependent directions are allowed.</remarks>
    public static bool TryReparameterizeSurfaceSecondOrder(ReadOnlySpan<Vector3d> evaluations, Vector2d firstDirection,
        Vector2d secondDirection, out (Point3d Position, Vector3d First, Vector3d Second,
            Vector3d FirstFirst, Vector3d FirstSecond, Vector3d SecondSecond) result)
    {
        result = default;
        if (evaluations.Length < 9 ||
            !double.IsFinite(firstDirection.X) || !double.IsFinite(firstDirection.Y) ||
            !double.IsFinite(secondDirection.X) || !double.IsFinite(secondDirection.Y))
            return false;

        var position = evaluations[0].AsPoint();
        var first = SurfaceFirst(evaluations[3], evaluations[1], firstDirection.X, firstDirection.Y);
        var second = SurfaceFirst(evaluations[3], evaluations[1], secondDirection.X, secondDirection.Y);
        var uu = evaluations[6];
        var uv = evaluations[4];
        var vv = evaluations[2];
        var firstFirst = SurfaceSecond(uu, uv, vv, firstDirection, firstDirection);
        var firstSecond = SurfaceSecond(uu, uv, vv, firstDirection, secondDirection);
        var secondSecond = SurfaceSecond(uu, uv, vv, secondDirection, secondDirection);
        if (!position.IsFinite || !first.IsFinite || !second.IsFinite ||
            !firstFirst.IsFinite || !firstSecond.IsFinite || !secondSecond.IsFinite)
            return false;

        result = (position, first, second, firstFirst, firstSecond, secondSecond);
        return true;
    }

    /// <summary>Evaluates up to three directional derivatives of a volume along a unit direction in UVW space.</summary>
    /// <param name="evaluations">
    /// A cubic grid with the position at index zero and partial D(i,j,k) at index (i * stride + j) * stride + k.
    /// The stride is maximumOrder + 1.
    /// </param>
    /// <param name="maximumOrder">The largest derivative order stored along each axis.</param>
    /// <param name="direction">The direction in parameter space. Its magnitude is normalized when derivatives are available.</param>
    /// <param name="result">The position and derivatives through the input order, capped at three.</param>
    /// <returns>False for an invalid grid, a zero or non-finite direction when derivatives are available, or a non-finite result.</returns>
    public static bool TryEvaluateVolume(ReadOnlySpan<Vector3d> evaluations, int maximumOrder,
        Vector3d direction, out DirectionalDerivatives3d result)
    {
        result = default;
        if (maximumOrder < 0)
            return false;
        var width = (long)maximumOrder + 1;
        if (width * width > evaluations.Length / width)
            return false;

        var position = evaluations[0].AsPoint();
        Vector3d? first = null;
        Vector3d? second = null;
        Vector3d? third = null;
        if (maximumOrder > 0)
        {
            if (!direction.TryNormalizeDirection(out var unit))
                return false;

            var stride = (int)width;
            var plane = stride * stride;
            var u = unit.X;
            var v = unit.Y;
            var w = unit.Z;
            first = evaluations[plane].Scale(u)
                .Add(evaluations[stride].Scale(v))
                .Add(evaluations[1].Scale(w));
            if (maximumOrder >= 2)
            {
                second = evaluations[2 * plane].Scale(u * u)
                    .Add(evaluations[plane + stride].Scale(2 * u * v))
                    .Add(evaluations[plane + 1].Scale(2 * u * w))
                    .Add(evaluations[2 * stride].Scale(v * v))
                    .Add(evaluations[stride + 1].Scale(2 * v * w))
                    .Add(evaluations[2].Scale(w * w));
            }
            if (maximumOrder >= 3)
            {
                third = evaluations[3 * plane].Scale(u * u * u)
                    .Add(evaluations[2 * plane + stride].Scale(3 * u * u * v))
                    .Add(evaluations[2 * plane + 1].Scale(3 * u * u * w))
                    .Add(evaluations[plane + 2 * stride].Scale(3 * u * v * v))
                    .Add(evaluations[plane + stride + 1].Scale(6 * u * v * w))
                    .Add(evaluations[plane + 2].Scale(3 * u * w * w))
                    .Add(evaluations[3 * stride].Scale(v * v * v))
                    .Add(evaluations[2 * stride + 1].Scale(3 * v * v * w))
                    .Add(evaluations[stride + 2].Scale(3 * v * w * w))
                    .Add(evaluations[3].Scale(w * w * w));
            }
        }

        var value = new DirectionalDerivatives3d(position, first, second, third);
        if (!value.IsFinite)
            return false;
        result = value;
        return true;
    }

    private static Vector3d SurfaceFirst(Vector3d du, Vector3d dv, double u, double v) =>
        du.Scale(u).Add(dv.Scale(v));

    private static Vector3d SurfaceSecond(Vector3d uu, Vector3d uv, Vector3d vv, Vector2d first, Vector2d second)
    {
        // Scale both directions before making their products, then restore their combined exponent.
        var firstPower = Exponent(Math.Max(Math.Abs(first.X), Math.Abs(first.Y)));
        var secondPower = Exponent(Math.Max(Math.Abs(second.X), Math.Abs(second.Y)));
        var x1 = Math.ScaleB(first.X, -firstPower);
        var y1 = Math.ScaleB(first.Y, -firstPower);
        var x2 = Math.ScaleB(second.X, -secondPower);
        var y2 = Math.ScaleB(second.Y, -secondPower);
        var x = x1 * x2;
        var cross = x1 * y2 + y1 * x2;
        var y = y1 * y2;
        var power = firstPower + secondPower;
        return new(Contract(uu.X, uv.X, vv.X), Contract(uu.Y, uv.Y, vv.Y), Contract(uu.Z, uv.Z, vv.Z));

        double Contract(double a, double b, double c)
        {
            var partialPower = Exponent(Math.Max(Math.Abs(a), Math.Max(Math.Abs(b), Math.Abs(c))));
            var sum = x * Math.ScaleB(a, -partialPower) + cross * Math.ScaleB(b, -partialPower) + y * Math.ScaleB(c, -partialPower);
            return Math.ScaleB(sum, power + partialPower);
        }
    }

    private static int Exponent(double magnitude) =>
        magnitude > 0 && double.IsFinite(magnitude) ? Math.ILogB(magnitude) : 0;
}
