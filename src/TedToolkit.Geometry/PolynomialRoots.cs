// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapted from SmPolynomial, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>Finds real roots of quadratic, cubic, and quartic equations using SMLib's degree-specific algorithms.</summary>
public static class PolynomialRoots
{
    /// <summary>Writes the computed roots in SMLib's order and returns the number written.</summary>
    /// <param name="coefficients">Three through five coefficients, in ascending powers.</param>
    /// <param name="roots">Storage with room for at least the nominal degree.</param>
    /// <param name="zeroTolerance">A positive, finite tolerance for degree reduction and discriminant tests.</param>
    /// <remarks>
    /// Coefficients near zero can reduce the effective degree. Repeated roots are reported
    /// once. The quadratic routine can return a repeated-root estimate for a small negative
    /// discriminant. Only the prefix indicated by the returned count is written.
    /// </remarks>
    /// <exception cref="ArgumentException">The number of coefficients or the root capacity is invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The tolerance is nonpositive or nonfinite.</exception>
    public static int Solve(ReadOnlySpan<double> coefficients, Span<double> roots, double zeroTolerance = 1e-12)
    {
        if (coefficients.Length is < 3 or > 5)
            throw new ArgumentException("Provide three through five coefficients.", nameof(coefficients));
        if (roots.Length < coefficients.Length - 1)
            throw new ArgumentException("Provide room for at least the nominal degree.", nameof(roots));
        if (!(zeroTolerance > 0) || !double.IsFinite(zeroTolerance))
            throw new ArgumentOutOfRangeException(nameof(zeroTolerance));

        var constant = coefficients[0];
        var linear = coefficients[1];
        var quadratic = coefficients[2];
        return coefficients.Length switch
        {
            3 => CopyQuadratic(SolveQuadratic(constant, linear, quadratic, zeroTolerance), roots),
            4 => SolveCubic(constant, linear, quadratic, coefficients[3], zeroTolerance, roots),
            _ => SolveQuartic(constant, linear, quadratic, coefficients[3], coefficients[4], zeroTolerance, roots),
        };
    }

    internal static (int Count, double First, double Second) SolveQuadratic(double constant, double linear, double quadratic, double zero)
    {
        if (Math.Abs(quadratic) < zero)
            return Math.Abs(linear) < zero ? default : (1, -constant / linear, 0);
        if (Math.Abs(constant) < zero)
            return Math.Abs(linear) < zero ? (1, 0, 0) : (2, 0, -linear / quadratic);

        var p = linear / (2 * quadratic);
        var discriminant = p * p - constant / quadratic;
        if (Math.Abs(discriminant) < zero || (discriminant < 0 && Math.Abs(discriminant) < 1e-6))
            return (1, -p, 0);
        if (discriminant < 0)
            return default;

        var root = Math.Sqrt(discriminant);
        return (2, root - p, -root - p);
    }

    private static int SolveCubic(double constant, double linear, double quadratic, double cubic, double zero, Span<double> roots)
    {
        if (Math.Abs(cubic) < zero)
            return CopyQuadratic(SolveQuadratic(constant, linear, quadratic, zero), roots);

        // Substitute x = y - a/3 to eliminate the quadratic term.
        var a = quadratic / cubic;
        var b = linear / cubic;
        var c = constant / cubic;
        var squaredA = a * a;
        var p = (1.0 / 3) * ((-1.0 / 3) * squaredA + b);
        var q = 0.5 * ((2.0 / 27) * a * squaredA - (1.0 / 3) * a * b + c);
        var cubedP = p * p * p;
        var discriminant = q * q + cubedP;
        var shift = (1.0 / 3) * a;

        if (Math.Abs(discriminant) < zero)
        {
            if (Math.Abs(q) < zero)
            {
                roots[0] = -shift;
                return 1;
            }

            var u = Math.Cbrt(-q);
            roots[0] = 2 * u - shift;
            roots[1] = -u - shift;
            return 2;
        }

        if (discriminant < 0)
        {
            var angle = (1.0 / 3) * Math.Acos(Math.Clamp(-q / Math.Sqrt(-cubedP), -1, 1));
            var radius = 2 * Math.Sqrt(-p);
            roots[0] = radius * Math.Cos(angle) - shift;
            roots[1] = -radius * Math.Cos(angle + Math.PI / 3) - shift;
            roots[2] = -radius * Math.Cos(angle - Math.PI / 3) - shift;
            return 3;
        }

        var squareRoot = Math.Sqrt(discriminant);
        roots[0] = (Math.Cbrt(squareRoot - q) - Math.Cbrt(squareRoot + q)) - shift;
        return 1;
    }

    private static int SolveQuartic(double constant, double linear, double quadratic, double cubic, double quartic,
        double zero, Span<double> roots)
    {
        Span<double> intermediate = stackalloc double[3];
        var count = 0;
        if (Math.Abs(quartic) < zero)
        {
            var degreeReducedCount = SolveCubic(constant, linear, quadratic, cubic, zero, intermediate);
            foreach (var root in intermediate[..degreeReducedCount])
                AddUniqueRoot(root, zero, roots, ref count);
            return count;
        }

        // Substitute x = y - a/4 to eliminate the cubic term.
        var a = cubic / quartic;
        var b = quadratic / quartic;
        var c = linear / quartic;
        var d = constant / quartic;
        var squaredA = a * a;
        var p = (-3.0 / 8) * squaredA + b;
        var q = (1.0 / 8) * squaredA * a - 0.5 * a * b + c;
        var r = (-3.0 / 256) * squaredA * squaredA + (1.0 / 16) * squaredA * b - 0.25 * a * c + d;
        if (Math.Abs(r) < zero)
        {
            // y is a factor when the reduced constant term vanishes.
            var cubicCount = SolveCubic(q, p, 0, 1, zero, intermediate);
            foreach (var root in intermediate[..cubicCount])
                AddUniqueRoot(root, zero, roots, ref count);
            AddUniqueRoot(0, zero, roots, ref count);
        }
        else
        {
            var resolventCount = SolveCubic(0.5 * r * p - (1.0 / 8) * q * q, -r, -0.5 * p, 1, zero, intermediate);
            var z = resolventCount == 0 ? 0 : intermediate[0];
            if (!TrySquareRoot(z * z - r, zero, out var u) || !TrySquareRoot(2 * z - p, zero, out var v))
                return count;

            var signedV = q < 0 ? -v : v;
            var first = SolveQuadratic(z - u, signedV, 1, zero);
            var second = SolveQuadratic(z + u, -signedV, 1, zero);
            AddQuadratic(first, zero, roots, ref count);
            AddQuadratic(second, zero, roots, ref count);
        }

        var shift = 0.25 * a;
        for (var i = 0; i < count; i++)
            roots[i] -= shift;
        return count;
    }

    private static bool TrySquareRoot(double value, double zero, out double root)
    {
        root = 0;
        if (Math.Abs(value) < zero)
            return true;
        if (!(value > 0))
            return false;
        root = Math.Sqrt(value);
        return true;
    }

    private static int CopyQuadratic((int Count, double First, double Second) solution, Span<double> roots)
    {
        if (solution.Count > 0)
            roots[0] = solution.First;
        if (solution.Count > 1)
            roots[1] = solution.Second;
        return solution.Count;
    }

    private static void AddQuadratic((int Count, double First, double Second) solution, double zero, Span<double> roots, ref int count)
    {
        if (solution.Count > 0)
            AddUniqueRoot(solution.First, zero, roots, ref count);
        if (solution.Count > 1)
            AddUniqueRoot(solution.Second, zero, roots, ref count);
    }

    private static void AddUniqueRoot(double root, double zero, Span<double> roots, ref int count)
    {
        foreach (var previous in roots[..count])
        {
            if (Math.Abs(root - previous) < zero)
                return;
        }
        roots[count++] = root;
    }

    internal static int IsolateBounded(ReadOnlySpan<double> coefficients, double min, double max, Span<double> roots)
    {
        while (coefficients.Length > 1 && coefficients[^1] == 0)
            coefficients = coefficients[..^1];
        var degree = coefficients.Length - 1;
        if (degree == 0)
            return 0;
        if (degree == 1)
        {
            var root = -coefficients[0] / coefficients[1];
            if (min <= root && root <= max)
            {
                roots[0] = root;
                return 1;
            }
            return 0;
        }

        // The derivative roots partition the interval into monotone pieces and expose even-multiplicity roots.
        Span<double> derivative = stackalloc double[4];
        for (var i = 1; i <= degree; i++)
            derivative[i - 1] = i * coefficients[i];
        Span<double> critical = stackalloc double[8];
        var breaks = IsolateBounded(derivative[..degree], min, max, critical);
        var count = 0;
        var left = min;
        var leftValue = EvaluatePolynomial(coefficients, left);
        var leftIsRoot = IsNumericalZero(coefficients, left, leftValue);
        if (leftIsRoot)
            roots[count++] = left;
        for (var i = 0; i <= breaks; i++)
        {
            var right = i == breaks ? max : critical[i];
            if (!(left < right))
                continue;
            var rightValue = EvaluatePolynomial(coefficients, right);
            var rightIsRoot = IsNumericalZero(coefficients, right, rightValue);
            if (!leftIsRoot && !rightIsRoot && Math.Sign(leftValue) != Math.Sign(rightValue))
                roots[count++] = RefineRoot(coefficients, left, right, leftValue, rightValue);
            if (rightIsRoot)
                roots[count++] = right;
            (left, leftValue, leftIsRoot) = (right, rightValue, rightIsRoot);
        }
        return count;
    }

    private static double RefineRoot(ReadOnlySpan<double> coefficients, double left, double right, double leftValue, double rightValue)
    {
        while (true)
        {
            var middle = left + (right - left) * .5;
            if (middle <= left || middle >= right)
                return Math.Abs(leftValue) < Math.Abs(rightValue) ? left : right;
            var value = EvaluatePolynomial(coefficients, middle);
            if (value == 0)
                return middle;
            if (Math.Sign(value) == Math.Sign(leftValue))
                (left, leftValue) = (middle, value);
            else
                (right, rightValue) = (middle, value);
        }
    }

    private static bool IsNumericalZero(ReadOnlySpan<double> coefficients, double parameter, double value)
    {
        var magnitude = Math.Abs(coefficients[^1]);
        for (var i = coefficients.Length - 2; i >= 0; i--)
            magnitude = magnitude * Math.Abs(parameter) + Math.Abs(coefficients[i]);
        return Math.Abs(value) <= 12 * 2.220446049250313e-16 * magnitude;
    }

    private static double EvaluatePolynomial(ReadOnlySpan<double> coefficients, double parameter)
    {
        var value = coefficients[^1];
        for (var i = coefficients.Length - 2; i >= 0; i--)
            value = Math.FusedMultiplyAdd(value, parameter, coefficients[i]);
        return value;
    }
}
