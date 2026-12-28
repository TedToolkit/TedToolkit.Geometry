// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// Adapts the curve derivative evaluation in N_CrvDerivs, USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurve
{
    /// <summary>Evaluates the point and first three derivatives from the requested side.</summary>
    /// <param name="parameter">A finite parameter in the closed domain.</param>
    /// <param name="side">The evaluation side at an interior knot. An endpoint always uses its in-domain span.</param>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the domain or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">Position or derivative evaluation exceeds the available precision.</exception>
    public CurveDerivatives3d EvaluateJet(double parameter, SplineKnotSide side = SplineKnotSide.Right)
    {
        Span<Vector3d> jet = stackalloc Vector3d[3];
        var point = EvaluateDerivatives(parameter, jet, side);
        return new(point, jet[0], jet[1], jet[2]);
    }

    /// <summary>Evaluates the position and the first through the requested order of Cartesian derivatives.</summary>
    /// <param name="parameter">A finite parameter in the closed domain.</param>
    /// <param name="derivatives">The destination, ordered from first derivative upward. Its length determines the order.</param>
    /// <param name="side">The evaluation side at an interior knot. An endpoint always uses its in-domain span.</param>
    /// <returns>The evaluated position.</returns>
    /// <remarks>
    /// Polynomial derivatives above the degree are zero. Rational curves may have nonzero derivatives above the degree.
    /// </remarks>
    /// <exception cref="ArgumentOutOfRangeException">The parameter is outside the domain or the side is invalid.</exception>
    /// <exception cref="ArithmeticException">Position or derivative evaluation exceeds the available precision.</exception>
    public Point3d EvaluateDerivatives(double parameter, Span<Vector3d> derivatives, SplineKnotSide side = SplineKnotSide.Right) =>
        EvaluateDerivatives(parameter, derivatives, side, extrapolate: false);

    internal Point3d EvaluateDerivatives(double parameter, Span<Vector3d> derivatives, SplineKnotSide side, bool extrapolate)
    {
        if (derivatives.Length <= 1)
        {
            var result = EvaluateCore(parameter, includeDerivative: derivatives.Length == 1, side, extrapolate);
            if (derivatives.Length == 1)
                derivatives[0] = result.Derivative;
            return result.Point;
        }

        var point = EvaluateCore(parameter, includeDerivative: false, side, extrapolate).Point;
        var span = SplineBasis.FindSpan(_knots, Degree, Math.Clamp(parameter, DomainStart, DomainEnd), side);
        var first = span - Degree;
        var widthPower = Math.ILogB(_knots[span + 1] - _knots[span]);
        var polynomialOrder = Math.Min(derivatives.Length, Degree);
        var rational = _weights.Length != 0;
        var order = rational ? derivatives.Length : polynomialOrder;
        var count = Degree + 1;
        var points = _controlPoints.AsSpan(first, count);
        ReadOnlySpan<double> weights = rational ? _weights.AsSpan(first, count) : [];
        var scale = ControlNetScale.Create(points, weights);

        Span<HomogeneousControl> homogeneous = polynomialOrder <= 64
            ? stackalloc HomogeneousControl[polynomialOrder + 1]
            : new HomogeneousControl[polynomialOrder + 1];
        EvaluateHomogeneousTaylor(parameter, span, widthPower, points, weights, scale, homogeneous);

        RestoreDerivatives(homogeneous, derivatives, order, widthPower, scale, rational, extrapolate);
        return point;
    }

    private static void RestoreDerivatives(ReadOnlySpan<HomogeneousControl> homogeneous, Span<Vector3d> derivatives,
        int order, int widthPower, ControlNetScale scale, bool rational, bool extrapolate)
    {
        Span<Vector3d> coefficients = order <= 64 ? stackalloc Vector3d[order + 1] : new Vector3d[checked(order + 1)];
        if (rational)
            RationalTaylorCoefficients(homogeneous, coefficients, extrapolate);
        else
            for (var i = 1; i < coefficients.Length; i++)
                coefficients[i] = homogeneous[i].Numerator;

        // Carry the factorial as a mantissa and power of two so the actual
        // derivative can remain representable even for a large order.
        var factorial = 1.0;
        var factorialPower = 0L;
        for (var i = 1; i < coefficients.Length; i++)
        {
            factorial *= i;
            var power = Math.ILogB(factorial);
            factorial = Math.ScaleB(factorial, -power);
            factorialPower += power;
            var derivativePower = factorialPower - (long)i * widthPower;
            var value = coefficients[i];
            value = new(
                RestoreDerivative(value.X, factorial, derivativePower + scale.X),
                RestoreDerivative(value.Y, factorial, derivativePower + scale.Y),
                RestoreDerivative(value.Z, factorial, derivativePower + scale.Z));
            if (!value.IsFinite)
                throw new ArithmeticException("The curve derivative exceeds the finite coordinate range.");
            coefficients[i] = value;
        }
        coefficients[1..].CopyTo(derivatives);
        derivatives[order..].Clear();
    }

    internal (int U, int V) ResolveStationaryUvApproach(double parameter, SplineKnotSide side, bool findU, bool findV)
    {
        var span = SplineBasis.FindSpan(_knots, Degree, parameter, side);
        var first = span - Degree;
        var count = Degree + 1;
        var points = _controlPoints.AsSpan(first, count);
        ReadOnlySpan<double> weights = _weights.Length == 0 ? [] : _weights.AsSpan(first, count);
        var scale = ControlNetScale.Create(points, weights);
        Span<HomogeneousControl> coefficients = count <= 64 ? stackalloc HomogeneousControl[count] : new HomogeneousControl[count];
        EvaluateHomogeneousTaylor(parameter, span, Math.ILogB(_knots[span + 1] - _knots[span]),
            points, weights, scale, coefficients);

        // For positive weights, the sign of the first nonzero numerator of C(t) - C(t0)
        // determines the approach. Work in normalized span units to avoid restoring large derivatives.
        var origin = coefficients[0];
        var u = 0;
        var v = 0;
        for (var order = 2; order < count && ((findU && u == 0) || (findV && v == 0)); order++)
        {
            var current = coefficients[order];
            var sign = side == SplineKnotSide.Left && (order & 1) != 0 ? -1 : 1;
            if (findU && u == 0)
                u = sign * DifferenceSign(current.Numerator.X, origin.Numerator.X, current.Weight, origin.Weight);
            if (findV && v == 0)
                v = sign * DifferenceSign(current.Numerator.Y, origin.Numerator.Y, current.Weight, origin.Weight);
        }
        return (u, v);

        static int DifferenceSign(double coefficient, double origin, double weight, double originWeight)
        {
            if (!double.IsFinite(coefficient) || !double.IsFinite(origin) ||
                !double.IsFinite(weight) || !(originWeight > 0 && double.IsFinite(originWeight)))
                throw new ArithmeticException("The stationary UV approach exceeds the available precision.");
            return Math.Sign(ScaledNumber.DifferenceOfProducts(ScaledNumber.From(coefficient), ScaledNumber.From(originWeight),
                ScaledNumber.From(origin), ScaledNumber.From(weight)).Significand);
        }
    }

    private void EvaluateHomogeneousTaylor(double parameter, int span, int widthPower, ReadOnlySpan<Point3d> points,
        ReadOnlySpan<double> weights, ControlNetScale scale, Span<HomogeneousControl> coefficients)
    {
        var count = points.Length;
        var order = coefficients.Length - 1;
        var rowLength = (long)count * coefficients.Length;
        if (rowLength > Array.MaxLength)
            throw new ArithmeticException("The derivative evaluation workspace exceeds the supported array size.");
        Span<double> rows = rowLength <= 512 ? stackalloc double[(int)rowLength] : new double[(int)rowLength];
        SplineBasis.EvaluateDegreeRows(_knots, parameter, span, Degree, Degree - order, rows);

        Span<HomogeneousControl> controls = count <= 64
            ? stackalloc HomogeneousControl[count]
            : new HomogeneousControl[count];
        InitializeControls(points, weights, scale, controls);
        for (var k = 0; k <= order; k++)
        {
            if (k > 0)
                DifferentiateControls(span - Degree, widthPower, k, controls);
            coefficients[k] = SumRow(rows.Slice(k * count, count - k), controls);
        }
    }

    private static void InitializeControls(ReadOnlySpan<Point3d> points, ReadOnlySpan<double> weights,
        ControlNetScale scale, Span<HomogeneousControl> controls)
    {
        var origin = NormalizeCoordinates(points[0], scale);
        for (var i = 0; i < points.Length; i++)
        {
            var weight = weights.IsEmpty ? 1 : Math.ScaleB(weights[i], -scale.Weight);
            var offset = NormalizeCoordinates(points[i], scale).Subtract(origin);
            controls[i] = new(offset.Scale(weight), weight);
        }
    }

    private void DifferentiateControls(int first, int widthPower, int k, Span<HomogeneousControl> controls)
    {
        var count = controls.Length;
        var degreeFactor = (count - k) / (double)k;
        for (var i = 0; i < count - k; i++)
        {
            var width = _knots[first + i + Degree + 1] - _knots[first + i + k];
            var inverseWidth = degreeFactor / Math.ScaleB(width, -widthPower);
            controls[i] = new(
                controls[i + 1].Numerator.Subtract(controls[i].Numerator).Scale(inverseWidth),
                (controls[i + 1].Weight - controls[i].Weight) * inverseWidth);
        }
    }

    private static HomogeneousControl SumRow(ReadOnlySpan<double> row, ReadOnlySpan<HomogeneousControl> controls)
    {
        var value = default(Vector3d);
        var denominator = 0.0;
        for (var i = 0; i < row.Length; i++)
        {
            var basis = row[i];
            if (basis == 0)
                continue;
            value = value.Add(controls[i].Numerator.Scale(basis));
            denominator += basis * controls[i].Weight;
        }
        return new(value, denominator);
    }

    private static void RationalTaylorCoefficients(ReadOnlySpan<HomogeneousControl> homogeneous, Span<Vector3d> coefficients,
        bool extrapolate)
    {
        var denominator = homogeneous[0].Weight;
        if (!double.IsFinite(denominator) || denominator == 0 || !extrapolate && denominator < 0)
            throw new ArithmeticException("The rational basis denominator is zero or outside its finite range.");
        for (var i = 0; i < coefficients.Length; i++)
        {
            var numerator = i < homogeneous.Length ? homogeneous[i].Numerator : default;
            for (var j = 1; j <= i && j < homogeneous.Length; j++)
                numerator = numerator.Subtract(coefficients[i - j].Scale(homogeneous[j].Weight));
            coefficients[i] = numerator.Divide(denominator);
        }
    }

    private static Vector3d NormalizeCoordinates(Point3d point, ControlNetScale scale) =>
        new(Math.ScaleB(point.X, -scale.X), Math.ScaleB(point.Y, -scale.Y), Math.ScaleB(point.Z, -scale.Z));

    private static double RestoreDerivative(double value, double factorial, long power)
    {
        if (value == 0 || !double.IsFinite(value))
            return value;
        // First and second derivatives have a unit factorial mantissa. The
        // power-of-two scaling needs only one rounding, including subnormals.
        if (factorial == 1)
            return Math.ScaleB(value, (int)Math.Clamp(power, int.MinValue, int.MaxValue));
        var valuePower = Math.ILogB(value);
        var unscaled = Math.ScaleB(value, -valuePower) * factorial;
        return Math.ScaleB(unscaled, (int)Math.Clamp(power + valuePower, int.MinValue, int.MaxValue));
    }
}
