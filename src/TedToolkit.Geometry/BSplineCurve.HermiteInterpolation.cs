// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts N_FitCrvFirstDeriv, N_FitCrvFirstDerivAndKnots, and N_FitCalcKnotsDerivs, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

/// <summary>A Cartesian point and first derivative with the associated scalar weight function and derivative.</summary>
/// <param name="Point">The sample position.</param>
/// <param name="Derivative">The Cartesian derivative with respect to the supplied parameter.</param>
/// <param name="Weight">The positive weight function value at the same parameter.</param>
/// <param name="WeightDerivative">The first derivative of the scalar weight function.</param>
public readonly record struct RationalSplineSample(Point3d Point, Vector3d Derivative, double Weight, double WeightDerivative = 0);

public sealed partial class BSplineCurve
{
    /// <summary>Interpolates the points and their first derivatives with a clamped quadratic or cubic B-spline.</summary>
    /// <param name="points">At least two finite points in sample order.</param>
    /// <param name="derivatives">One finite derivative per point, with respect to the generated parameter in [0, 1].</param>
    /// <param name="degree">Two or three.</param>
    /// <param name="parameterization">The rule used to generate sample parameters.</param>
    /// <exception cref="ArgumentException">The input vectors or sample spacing cannot define the interpolation.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree or parameterization is unsupported.</exception>
    /// <exception cref="ArithmeticException">The control net cannot be computed with finite precision.</exception>
    public static BSplineCurve InterpolateWithDerivatives(ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> derivatives,
        int degree = 3, SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength)
    {
        ValidateHermiteSamples(points, derivatives, degree, nameof(derivatives));
        var parameters = GetInterpolationParameters(points, parameterization);
        return SolveHermite(points, derivatives, parameters, [], degree);
    }

    /// <summary>Interpolates the points with prescribed tangent directions in a clamped quadratic or cubic B-spline.</summary>
    /// <param name="points">At least two finite points in sample order.</param>
    /// <param name="tangents">One finite, nonzero forward direction per point.</param>
    /// <param name="degree">Two or three.</param>
    /// <param name="parameterization">The rule used to generate sample parameters in [0, 1].</param>
    /// <remarks>Each direction is normalized and given the total length of the sample polygon as its magnitude.</remarks>
    /// <exception cref="ArgumentException">The tangent vectors or sample spacing cannot define the interpolation.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree or parameterization is unsupported.</exception>
    /// <exception cref="ArithmeticException">The polygon length or control net cannot be computed with finite precision.</exception>
    public static BSplineCurve InterpolateWithTangents(ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> tangents,
        int degree = 3, SplineInterpolationParameterization parameterization = SplineInterpolationParameterization.ChordLength)
    {
        ValidateHermiteSamples(points, tangents, degree, nameof(tangents));
        var parameters = GetInterpolationParameters(points, parameterization);
        var length = GetSamplePolygonLength(points);
        var derivatives = new Vector3d[tangents.Length];
        for (var i = 0; i < tangents.Length; i++)
        {
            if (!tangents[i].TryNormalizeDirection(out var unit))
                throw new ArgumentException("Each tangent direction must be nonzero.", nameof(tangents));
            derivatives[i] = unit.Scale(length);
        }
        return SolveHermite(points, derivatives, parameters, [], degree);
    }

    internal static double GetSamplePolygonLength(ReadOnlySpan<Point3d> points)
    {
        var length = 0.0;
        for (var i = 1; i < points.Length; i++)
            length += points[i].OffsetFrom(points[i - 1]).Length;
        if (!double.IsFinite(length))
            throw new ArithmeticException("The length of the sample polygon exceeds the finite coordinate range.");
        return length;
    }

    /// <summary>Interpolates Cartesian positions and first derivatives at specified parameters.</summary>
    /// <param name="points">At least two finite points in sample order.</param>
    /// <param name="derivatives">One finite first derivative per point in the supplied parameter units.</param>
    /// <param name="parameters">One finite, strictly increasing parameter per sample, with finite total width.</param>
    /// <param name="knots">A compatible clamped expanded knot vector, or empty to generate one.</param>
    /// <param name="degree">Two or three.</param>
    /// <exception cref="ArgumentException">The data, parameters, or knot vector are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree is unsupported.</exception>
    /// <exception cref="ArithmeticException">The constraints do not yield a finite control net in the given basis.</exception>
    public static BSplineCurve InterpolateWithDerivatives(ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> derivatives,
        ReadOnlySpan<double> parameters, ReadOnlySpan<double> knots = default, int degree = 3)
    {
        ValidateHermiteSamples(points, derivatives, degree, nameof(derivatives));
        ValidateInterpolationParameters(parameters, points.Length);
        return SolveHermite(points, derivatives, parameters, knots, degree);
    }

    /// <summary>Interpolates Cartesian samples and their first derivatives using a rational B-spline.</summary>
    /// <param name="samples">At least two finite samples with positive weights.</param>
    /// <param name="parameters">One finite, strictly increasing parameter per sample, with finite total width.</param>
    /// <param name="knots">A compatible clamped expanded knot vector, or empty to generate one.</param>
    /// <param name="degree">Two or three.</param>
    /// <remarks>The solve interpolates the weighted position and scalar weight functions and both of their derivatives.</remarks>
    /// <exception cref="ArgumentException">The sample data, parameters, or knot vector are invalid.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The degree is unsupported.</exception>
    /// <exception cref="ArithmeticException">The constraints do not yield finite controls with positive weights.</exception>
    public static BSplineCurve InterpolateWithDerivatives(ReadOnlySpan<RationalSplineSample> samples,
        ReadOnlySpan<double> parameters, ReadOnlySpan<double> knots = default, int degree = 3)
    {
        ValidateHermiteSize(samples.Length, degree, nameof(samples));
        ValidateInterpolationParameters(parameters, samples.Length);
        var expanded = GetHermiteKnots(parameters, knots, degree);
        var system = CreateHermiteCollocation(parameters, expanded, degree, rational: true, out var rows);
        for (var i = 0; i < samples.Length; i++)
        {
            var sample = samples[i];
            if (!sample.Point.IsFinite || !sample.Derivative.IsFinite ||
                !(sample.Weight > 0 && double.IsFinite(sample.Weight)) || !double.IsFinite(sample.WeightDerivative))
                throw new ArgumentException("Every rational sample requires finite components and a positive weight.", nameof(samples));
            var point = sample.Point.OffsetFrom(default);
            var control = point.Scale(sample.Weight);
            var tangent = sample.Derivative.Scale(sample.Weight).Add(point.Scale(sample.WeightDerivative));
            if (!control.IsFinite || !tangent.IsFinite)
                throw new ArithmeticException("The homogeneous sample exceeds the finite coordinate range.");
            rows[i].Write(system, control, tangent, sample.Weight, sample.WeightDerivative);
        }

        var controls = system.Solve();
        return new(degree, controls, expanded, system.Weights);
    }

    private static void ValidateHermiteSamples(ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> vectors, int degree, string argument)
    {
        ValidateHermiteSize(points.Length, degree, nameof(points));
        if (vectors.Length != points.Length)
            throw new ArgumentException("Provide one vector per sample point.", argument);
        foreach (var point in points)
            if (!point.IsFinite)
                throw new ArgumentException("Every sample point must be finite.", nameof(points));
        foreach (var vector in vectors)
            if (!vector.IsFinite)
                throw new ArgumentException("Every sample vector must be finite.", argument);
    }

    private static void ValidateHermiteSize(int count, int degree, string argument)
    {
        if (degree is not (2 or 3))
            throw new ArgumentOutOfRangeException(nameof(degree), "Point and first-derivative interpolation requires degree two or three.");
        if (count < 2 || 2L * count + degree + 1 > Array.MaxLength)
            throw new ArgumentException("Provide at least two samples and a representable control count.", argument);
    }

    private static BSplineCurve SolveHermite(ReadOnlySpan<Point3d> points, ReadOnlySpan<Vector3d> derivatives,
        ReadOnlySpan<double> parameters, ReadOnlySpan<double> knots, int degree)
    {
        var expanded = GetHermiteKnots(parameters, knots, degree);
        var system = CreateHermiteCollocation(parameters, expanded, degree, rational: false, out var rows);
        for (var i = 0; i < points.Length; i++)
            rows[i].Write(system, points[i].OffsetFrom(default), derivatives[i]);
        return new(degree, system.Solve(), expanded);
    }

    private static ReadOnlySpan<double> GetHermiteKnots(ReadOnlySpan<double> parameters, ReadOnlySpan<double> knots, int degree)
    {
        var count = 2 * parameters.Length;
        if (knots.IsEmpty)
            return GenerateHermiteKnots(parameters, degree);
        if (knots.Length != count + degree + 1 || knots[degree] != parameters[0] || knots[count] != parameters[^1])
            throw new ArgumentException("The supplied knot count or active domain does not match the sample parameters.", nameof(knots));
        SplineBasis.ValidateKnots(knots, degree, count, nameof(knots));
        return knots;
    }

    internal static double[] GenerateHermiteKnots(ReadOnlySpan<double> parameters, int degree)
    {
        var count = 2 * parameters.Length;
        var knots = new double[count + degree + 1];
        knots.AsSpan(0, degree + 1).Fill(parameters[0]);
        knots.AsSpan(count).Fill(parameters[^1]);
        if (degree == 2)
        {
            // A sample at an interior knot has continuous quadratic first derivatives on both sides.
            var next = degree + 1;
            for (var i = 0; i < parameters.Length - 1; i++)
            {
                if (i != 0)
                    knots[next++] = parameters[i];
                knots[next++] = BlendParameter(parameters[i], parameters[i + 1], 0.5);
            }
        }
        else if (parameters.Length > 2)
        {
            knots[degree + 1] = BlendParameter(parameters[0], parameters[1], 0.5);
            var next = degree + 2;
            for (var i = 1; i < parameters.Length - 2; i++)
            {
                knots[next++] = BlendParameter(parameters[i], parameters[i + 1], 1.0 / 3);
                knots[next++] = BlendParameter(parameters[i], parameters[i + 1], 2.0 / 3);
            }
            knots[^5] = BlendParameter(parameters[^2], parameters[^1], 0.5);
        }
        for (var i = degree + 1; i <= count; i++)
            if (!(knots[i - 1] < knots[i]))
                throw new ArithmeticException("The generated interpolation knots cannot be separated.");
        return knots;
    }

    private static double BlendParameter(double lower, double upper, double fraction) =>
        Math.FusedMultiplyAdd(upper - lower, fraction, lower);

    internal static SplineCollocation CreateHermiteCollocation(ReadOnlySpan<double> parameters, ReadOnlySpan<double> knots,
        int degree, bool rational, out HermiteRows[] rows)
    {
        var system = new SplineCollocation(2 * parameters.Length, degree, rational);
        rows = new HermiteRows[parameters.Length];
        for (var i = 0; i < parameters.Length; i++)
            rows[i] = SetHermiteCoefficients(system, knots, degree, parameters, i);
        return system;
    }

    internal readonly record struct HermiteRows(int PositionRow, int DerivativeRow, double DerivativeScale, bool Divide)
    {
        public void Write(SplineCollocation system, Vector3d position, Vector3d derivative, double weight = 0, double rate = 0)
        {
            system.SetValue(PositionRow, position, weight);
            system.SetValue(DerivativeRow, Divide ? derivative.Divide(DerivativeScale) : derivative.Scale(DerivativeScale),
                Divide ? rate / DerivativeScale : rate * DerivativeScale);
        }
    }

    private static HermiteRows SetHermiteCoefficients(SplineCollocation system, ReadOnlySpan<double> knots, int degree,
        ReadOnlySpan<double> parameters, int index)
    {
        var firstPoint = index == 0;
        var lastPoint = index == parameters.Length - 1;
        var positionRow = 2 * index;
        var derivativeRow = positionRow + 1;
        if (lastPoint)
            (positionRow, derivativeRow) = (derivativeRow, positionRow);

        if (firstPoint || lastPoint)
        {
            system.Set(positionRow, positionRow, 1);
            var firstControl = firstPoint ? 0 : positionRow - 1;
            system.Set(derivativeRow, firstControl, -1);
            system.Set(derivativeRow, firstControl + 1, 1);
            var width = firstPoint ? knots[degree + 1] - parameters[0] : parameters[^1] - knots[positionRow];
            return new(positionRow, derivativeRow, width / degree, Divide: false);
        }

        Span<double> basis = stackalloc double[degree + 1];
        Span<double> partials = stackalloc double[degree + 1];
        var first = SplineBasis.Evaluate(knots, parameters[index], basis, partials);
        // Remove the parameter units from the derivative row before testing pivots.
        var scale = 0.0;
        foreach (var coefficient in partials)
            scale = Math.Max(scale, Math.Abs(coefficient));
        if (!(scale > 0 && double.IsFinite(scale)))
            throw new ArithmeticException("The sample derivative coefficients exceed double precision.");
        for (var j = 0; j <= degree; j++)
        {
            system.Set(positionRow, first + j, basis[j]);
            system.Set(derivativeRow, first + j, partials[j] / scale);
        }
        return new(positionRow, derivativeRow, scale, Divide: true);
    }
}
