// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmApiCreateCurve, N_FitCrvInterp, and N_FitCrvHighDerivs in USD BRep v1.0.2. See NOTICE.

namespace TedToolkit.Geometry;

/// <summary>How interpolation assigns parameter values to a sequence of points.</summary>
public enum SplineInterpolationParameterization
{
    /// <summary>Assigns equally spaced parameters. Successive points may coincide.</summary>
    Uniform,

    /// <summary>Spaces the parameters in proportion to the distances between successive points.</summary>
    ChordLength,

    /// <summary>Spaces the parameters in proportion to the square roots of the successive distances.</summary>
    Centripetal,
}

public sealed partial class BSplineCurve
{
    /// <summary>Creates a clamped polynomial cubic with the supplied control polygon on [0, 1].</summary>
    /// <param name="controlPoints">At least four finite Cartesian control points.</param>
    /// <remarks>
    /// For <c>n</c> controls, the simple interior knots are <c>i / (n - 2)</c> for
    /// <c>i = 1, …, n - 4</c>. The two end knots occur four times.
    /// </remarks>
    /// <exception cref="ArgumentException">The control polygon has fewer than four points or has nonfinite coordinates.</exception>
    public static BSplineCurve CreateCubicFromControlPoints(ReadOnlySpan<Point3d> controlPoints)
    {
        const int degree = 3;
        if (controlPoints.Length <= degree)
            throw new ArgumentException("A cubic requires at least four control points.", nameof(controlPoints));
        var knots = new double[checked(controlPoints.Length + degree + 1)];
        for (var i = 1; i < controlPoints.Length - degree; i++)
            knots[degree + i] = i / (double)(controlPoints.Length - 2);
        knots.AsSpan(controlPoints.Length).Fill(1);
        return new(degree, controlPoints, knots);
    }

    /// <summary>Interpolates ordered points with a clamped polynomial B-spline on [0, 1].</summary>
    /// <param name="points">At least two finite sample points.</param>
    /// <param name="degree">The positive degree, less than the number of point and derivative constraints.</param>
    /// <param name="parameterization">The rule used to assign the sample parameters in [0, 1].</param>
    /// <param name="startDerivatives">Optional derivatives of orders one through degree minus one at parameter zero.</param>
    /// <param name="endDerivatives">Optional derivatives of orders one through degree minus one at parameter one.</param>
    /// <remarks>
    /// Chord length and centripetal parameterization require successive points to be more than 1e-12 units apart.
    /// Derivatives use the generated spline parameter.
    /// </remarks>
    /// <exception cref="ArgumentException">The points, degree, or derivative constraints are incompatible or nonfinite.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The parameterization is unsupported.</exception>
    /// <exception cref="ArithmeticException">The parameters or interpolating control net cannot be computed with finite precision.</exception>
    public static BSplineCurve Interpolate(
        ReadOnlySpan<Point3d> points, int degree = 3,
        SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.Uniform,
        ReadOnlySpan<Vector3d> startDerivatives = default, ReadOnlySpan<Vector3d> endDerivatives = default)
    {
        ValidateInterpolation(points, degree, startDerivatives, endDerivatives);
        var parameters = GetInterpolationParameters(points, parameterization);
        return InterpolateCore(points, parameters, degree, startDerivatives, endDerivatives);
    }

    /// <summary>Interpolates ordered points at their supplied parameters with a clamped polynomial B-spline.</summary>
    /// <param name="points">At least two finite sample points.</param>
    /// <param name="parameters">One strictly increasing finite parameter per point, with finite total width.</param>
    /// <param name="degree">The positive degree, less than the number of points.</param>
    /// <exception cref="ArgumentException">The points, parameters, or degree are incompatible.</exception>
    /// <exception cref="ArithmeticException">The interpolating control net cannot be computed with finite precision.</exception>
    public static BSplineCurve Interpolate(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> parameters, int degree = 3)
    {
        ValidateInterpolation(points, degree, [], []);
        ValidateInterpolationParameters(parameters, points.Length);
        return InterpolateCore(points, parameters, degree, [], []);
    }

    private static void ValidateInterpolationParameters(ReadOnlySpan<double> parameters, int count)
    {
        if (parameters.Length != count || !double.IsFinite(parameters[^1] - parameters[0]))
            throw new ArgumentException("Provide one parameter per point and a finite parameter range.", nameof(parameters));
        for (var i = 1; i < parameters.Length; i++)
            if (!(parameters[i - 1] < parameters[i]))
                throw new ArgumentException("The parameters must be strictly increasing.", nameof(parameters));
    }

    private static void ValidateInterpolation(ReadOnlySpan<Point3d> points, int degree,
        ReadOnlySpan<Vector3d> startDerivatives, ReadOnlySpan<Vector3d> endDerivatives)
    {
        if (points.Length < 2)
            throw new ArgumentException("Interpolation requires at least two distinct parameter positions.", nameof(points));
        ArgumentOutOfRangeException.ThrowIfNegativeOrZero(degree);
        var count = (long)points.Length + startDerivatives.Length + endDerivatives.Length;
        if (degree >= count)
            throw new ArgumentOutOfRangeException(nameof(degree), "The degree must be below the total number of constraints.");
        if (count + degree + 1 > Array.MaxLength)
            throw new ArgumentException("The resulting knot vector would exceed the supported array size.", nameof(points));
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("Every interpolation point must be finite.", nameof(points));
        ValidateDerivatives(startDerivatives, degree, nameof(startDerivatives));
        ValidateDerivatives(endDerivatives, degree, nameof(endDerivatives));
    }

    private static void ValidateDerivatives(ReadOnlySpan<Vector3d> derivatives, int degree, string argument)
    {
        if (derivatives.Length >= degree)
            throw new ArgumentException("Each derivative order must be below the degree.", argument);
        foreach (var derivative in derivatives)
            if (!derivative.IsFinite)
                throw new ArgumentException("Every derivative must be finite.", argument);
    }

    private static double[] GetInterpolationParameters(ReadOnlySpan<Point3d> points,
        SplineInterpolationParameterization parameterization, double minimumChordLength = 1e-12, bool allowRepeatedSites = false)
    {
        if (parameterization is not (SplineInterpolationParameterization.Uniform or
            SplineInterpolationParameterization.ChordLength or SplineInterpolationParameterization.Centripetal))
            throw new ArgumentOutOfRangeException(nameof(parameterization));
        var parameters = new double[points.Length];
        var last = points.Length - 1;
        if (parameterization == SplineInterpolationParameterization.Uniform)
        {
            var step = 1.0 / last;
            for (var i = 1; i < last; i++)
                parameters[i] = i * step;
        }
        else
        {
            var largest = 0.0;
            for (var i = 1; i <= last; i++)
            {
                var distance = points[i].OffsetFrom(points[i - 1]).Length;
                if (!double.IsFinite(distance))
                    throw new ArithmeticException("The distance between successive points exceeds the finite coordinate range.");
                if (distance <= minimumChordLength && !(allowRepeatedSites && distance == 0))
                    throw new ArgumentException("Distance-based interpolation requires separated successive points.", nameof(points));
                var spacing = parameterization == SplineInterpolationParameterization.Centripetal ? Math.Sqrt(distance) : distance;
                parameters[i] = spacing;
                largest = Math.Max(largest, spacing);
            }

            if (largest > 0)
            {
                // Accumulate ratios so several large distances cannot overflow the total.
                var total = 0.0;
                for (var i = 1; i <= last; i++)
                    total += parameters[i] / largest;
                for (var i = 1; i < last; i++)
                {
                    var parameter = parameters[i - 1] + (parameters[i] / largest) / total;
                    if (!allowRepeatedSites && !(parameters[i - 1] < parameter && parameter < 1))
                        throw new ArithmeticException("The spacing cannot produce distinct interpolation parameters.");
                    parameters[i] = Math.Min(parameter, 1);
                }
            }
        }
        parameters[last] = 1;
        return parameters;
    }

    private static BSplineCurve InterpolateCore(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> parameters,
        int degree, ReadOnlySpan<Vector3d> startDerivatives, ReadOnlySpan<Vector3d> endDerivatives)
    {
        var knots = AverageInterpolationKnots(parameters, degree, startDerivatives.Length, endDerivatives.Length);
        return SolveInterpolatingCurve(points, parameters, knots, degree, startDerivatives, endDerivatives, degree - 1);
    }

    internal static double[] AverageInterpolationKnots(ReadOnlySpan<double> parameters, int degree, int startCount, int endCount)
    {
        var count = parameters.Length + startCount + endCount;
        var knots = new double[count + degree + 1];
        knots.AsSpan(0, degree + 1).Fill(parameters[0]);
        knots.AsSpan(count).Fill(parameters[^1]);
        var previousLower = -1;
        var previousUpper = -1;
        for (var i = degree + 1; i < count; i++)
        {
            var first = i - degree - startCount;
            var lower = Math.Max(0, first);
            var upper = Math.Min(parameters.Length, first + degree);
            var knot = SplineKnots.Average(parameters[lower..upper]);
            // A high-degree fit with few sites and many endpoint constraints
            // can use the same truncated averaging window more than once.
            var repeatedWindow = lower == previousLower && upper == previousUpper;
            if (!(knot < parameters[^1] && (knots[i - 1] < knot || (repeatedWindow && knots[i - 1] == knot))))
                throw new SplineSolveException(GordonFitFailure.Knots, "The interpolation knots cannot be separated in double precision.");
            knots[i] = knot;
            previousLower = lower;
            previousUpper = upper;
        }
        return knots;
    }

    internal static BSplineCurve SolveInterpolatingCurve(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> parameters,
        ReadOnlySpan<double> knots, int degree, ReadOnlySpan<Vector3d> startDerivatives,
        ReadOnlySpan<Vector3d> endDerivatives, int halfBand)
    {
        if (degree == 1)
            return new(1, points, knots);

        var count = points.Length + startDerivatives.Length + endDerivatives.Length;
        var system = new SplineCollocation(count, halfBand);
        system.Set(0, 0, 1);
        system.Set(count - 1, count - 1, 1);
        system.SetValue(0, new(points[0].X, points[0].Y, points[0].Z));
        system.SetValue(count - 1, new(points[^1].X, points[^1].Y, points[^1].Z));

        Span<double> coefficients = degree < 64 ? stackalloc double[degree + 1] : new double[degree + 1];
        for (var i = 1; i < points.Length - 1; i++)
        {
            var row = startDerivatives.Length + i;
            var first = SplineBasis.Evaluate(knots, parameters[i], coefficients, []);
            for (var j = 0; j < coefficients.Length; j++)
                system.Set(row, first + j, coefficients[j]);
            system.SetValue(row, new(points[i].X, points[i].Y, points[i].Z));
        }
        for (var k = 1; k <= startDerivatives.Length; k++)
            WriteEndDerivative(system, knots, degree, k, k, 0, startDerivatives[k - 1], coefficients);
        for (var k = 1; k <= endDerivatives.Length; k++)
            WriteEndDerivative(system, knots, degree, k, count - 1 - k, count - 1 - k, endDerivatives[k - 1], coefficients);

        return new(degree, system.Solve(), knots);
    }

    private static void WriteEndDerivative(SplineCollocation system, ReadOnlySpan<double> knots, int degree,
        int order, int row, int firstControl, Vector3d value, Span<double> coefficients)
    {
        coefficients = coefficients[..(order + 1)];
        GetEndDerivativeCoefficients(knots, degree, order, firstControl, coefficients);
        var scale = 0.0;
        foreach (var coefficient in coefficients)
            scale = Math.Max(scale, Math.Abs(coefficient));
        if (!(scale > 0 && double.IsFinite(scale)))
            throw new ArithmeticException("The endpoint derivative coefficients exceed double precision.");
        for (var i = 0; i < coefficients.Length; i++)
            system.Set(row, firstControl + i, coefficients[i] / scale);
        system.SetValue(row, value.Divide(scale));
    }

    private static void GetEndDerivativeCoefficients(ReadOnlySpan<double> knots, int degree, int order,
        int firstControl, Span<double> coefficients)
    {
        coefficients.Clear();
        coefficients[0] = 1;
        // Expand the derivative control polygon recurrence back into coefficients of the original controls.
        for (var level = order; level > 0; level--)
        {
            for (var i = order - level; i >= 0; i--)
            {
                var column = firstControl + i;
                var width = knots[column + degree + 1] - knots[column + level];
                var factor = (degree - level + 1) * coefficients[i] / width;
                coefficients[i + 1] += factor;
                coefficients[i] = -factor;
            }
        }
    }
}
