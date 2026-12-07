// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the Bernstein products and continuity restoration in SolidCore's nurbs/funcs_adv.rs.

using ProjectiveControl = TedToolkit.Geometry.HomogeneousBSplineCurve.ProjectiveControl;

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurveFunction
{
    /// <summary>Constructs the pointwise product of two scalar spline functions.</summary>
    /// <param name="other">The other factor.</param>
    /// <returns>A spline whose degree is the sum of the degrees of the factors.</returns>
    /// <remarks>The shorter domain is affinely mapped to the longer domain. For equal lengths the other
    /// factor's domain is used. A single-span constant uses the domain of the nonconstant factor.</remarks>
    /// <exception cref="ArgumentNullException">The other factor is null.</exception>
    /// <exception cref="ArgumentException">The combined degree exceeds 17 or the result exceeds array capacity.</exception>
    /// <exception cref="ArithmeticException">A mapped knot or product coefficient cannot be represented.</exception>
    public BSplineCurveFunction Multiply(BSplineCurveFunction other)
    {
        ArgumentNullException.ThrowIfNull(other);
        var (knots, controls) = SplineFunctionProduct.Create<ScaledNumber>(_knots, Degree, Domain, ReadScaledControls(_coefficients),
            other._knots, other.Degree, other.Domain, ReadScaledControls(other._coefficients),
            static (factor, coefficient) => coefficient.Multiply(factor));
        var values = new double[controls.Length];
        for (var i = 0; i < values.Length; i++)
            values[i] = SplineBasis.ToFiniteFunctionValue(controls[i]);
        return new(Degree + other.Degree, values, knots);
    }

    /// <summary>Multiplies a homogeneous curve's numerator by this function and preserves its weight function.</summary>
    /// <param name="curve">The homogeneous curve, on its active domain.</param>
    /// <returns>The product in a common parameterization, using the domain rules of <see cref="Multiply"/>.</returns>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The combined degree exceeds 17 or the result exceeds array capacity.</exception>
    /// <exception cref="ArithmeticException">A mapped knot or product coefficient cannot be represented.</exception>
    public HomogeneousBSplineCurve MultiplyNumerator(HomogeneousBSplineCurve curve) => MultiplyCurve(curve, multiplyWeight: false);

    /// <summary>Multiplies all four components of a homogeneous curve by this function.</summary>
    /// <param name="curve">The homogeneous curve, on its active domain.</param>
    /// <returns>The product in a common parameterization, using the domain rules of <see cref="Multiply"/>.</returns>
    /// <remarks>A zero of the function produces a zero evaluated weight in exact arithmetic.</remarks>
    /// <exception cref="ArgumentNullException">The curve is null.</exception>
    /// <exception cref="ArgumentException">The combined degree exceeds 17 or the result exceeds array capacity.</exception>
    /// <exception cref="ArithmeticException">A mapped knot or product coefficient cannot be represented.</exception>
    public HomogeneousBSplineCurve MultiplyHomogeneous(HomogeneousBSplineCurve curve) => MultiplyCurve(curve, multiplyWeight: true);

    private HomogeneousBSplineCurve MultiplyCurve(HomogeneousBSplineCurve curve, bool multiplyWeight)
    {
        ArgumentNullException.ThrowIfNull(curve);
        var source = new ProjectiveControl[curve.ControlPoints.Length];
        for (var i = 0; i < source.Length; i++)
            source[i] = ProjectiveControl.From(curve.ControlPoints[i]);
        var (knots, controls) = SplineFunctionProduct.Create<ProjectiveControl>(_knots, Degree, Domain, ReadScaledControls(_coefficients),
            curve.Knots, curve.Degree, new(curve.DomainStart, curve.DomainEnd), source,
            multiplyWeight ? static (factor, control) => control.Scale(factor)
                : static (factor, control) => new(control.X.Multiply(factor), control.Y.Multiply(factor), control.Z.Multiply(factor), control.Weight));
        var values = new HomogeneousPoint3d[controls.Length];
        for (var i = 0; i < values.Length; i++)
            values[i] = controls[i].ToPoint();
        return new(Degree + curve.Degree, values, knots);
    }
}

internal static class SplineFunctionProduct
{
    internal static (double[] Knots, T[] Controls) Create<T>(ReadOnlySpan<double> leftKnots, int leftDegree,
        ParameterInterval leftDomain, ReadOnlySpan<ScaledNumber> leftControls, ReadOnlySpan<double> rightKnots, int rightDegree,
        ParameterInterval rightDomain, ReadOnlySpan<T> rightControls, Func<ScaledNumber, T, T> scale)
        where T : struct, ISplineControl<T>
    {
        var degree = leftDegree + rightDegree;
        if (degree > 17)
            throw new ArgumentException("The combined spline degree must not exceed 17.");
        var domain = SelectDomain(leftDomain, rightDomain, leftControls.Length == 1, rightControls.Length == 1);
        var a = MapKnots(leftKnots, leftDomain, domain);
        var b = MapKnots(rightKnots, rightDomain, domain);
        var multiplicities = new SortedDictionary<double, int> { [domain.Min] = degree + 1, [domain.Max] = degree + 1 };
        AddInteriorMultiplicities(multiplicities, a, leftDegree, rightDegree);
        AddInteriorMultiplicities(multiplicities, b, rightDegree, leftDegree);

        var knotCount = multiplicities.Values.Sum(count => (long)count);
        if (knotCount > Array.MaxLength)
            throw new ArgumentException("The product's knot vector exceeds array capacity.");
        var knots = new double[(int)knotCount];
        var boundaries = new (double Knot, int Multiplicity, int Offset)[multiplicities.Count];
        var cursor = 0;
        var boundary = 0;
        foreach (var (knot, count) in multiplicities)
        {
            boundaries[boundary++] = (knot, count, cursor);
            knots.AsSpan(cursor, count).Fill(knot);
            cursor += count;
        }

        var result = new T[knots.Length - degree - 1];
        var scalars = new ScaledNumber[leftDegree + 1];
        var other = new T[rightDegree + 1];
        var aWork = new ScaledNumber[scalars.Length];
        var bWork = new T[other.Length];
        var piece = new T[degree + 1];
        Span<double> tuple = stackalloc double[degree];
        Span<double> weights = stackalloc double[Math.Min(leftDegree, rightDegree) + 1];
        var resultIndex = 0;
        for (var i = 0; i < boundaries.Length - 1; i++)
        {
            var (lo, loMultiplicity, offset) = boundaries[i];
            var (hi, hiMultiplicity, _) = boundaries[i + 1];
            ReadBezier(a, leftDegree, leftControls, lo, hi, scalars, aWork, tuple);
            ReadBezier(b, rightDegree, rightControls, lo, hi, other, bWork, tuple);
            for (var row = 0; row <= degree; row++)
            {
                var first = SplineControlNet.FillProductWeights(leftDegree, rightDegree, row, weights, out var count);
                var value = scale(scalars[first], other[row - first]);
                var mass = weights[0];
                for (var k = 1; k < count; k++)
                {
                    var index = first + k;
                    mass += weights[k];
                    value = T.Blend(value, scale(scalars[index], other[row - index]), weights[k] / mass);
                }
                piece[row] = value;
            }

            var leftDeficit = degree - loMultiplicity;
            var rightDeficit = degree - hiMultiplicity;
            if (leftDeficit < 0)
                result[resultIndex++] = piece[0];
            var firstRow = leftDeficit > 0 ? (leftDeficit + 2) / 2 : 1;
            var lastRow = rightDeficit > 0 ? degree - (rightDeficit + 1) / 2 : degree;
            if (leftDeficit > 1)
                SplineDegreeElevation.ReconcileJoin<T>(result, piece, knots, offset, resultIndex, firstRow, leftDeficit, degree, lo, hi);
            var written = lastRow - firstRow + 1;
            piece.AsSpan(firstRow, written).CopyTo(result.AsSpan(resultIndex));
            resultIndex += written;
        }

        if (resultIndex != result.Length)
            throw new ArithmeticException("The spline product produced an inconsistent control count.");
        return (knots, result);
    }

    private static ParameterInterval SelectDomain(ParameterInterval left, ParameterInterval right, bool leftConstant, bool rightConstant)
    {
        if (leftConstant)
            return right;
        if (rightConstant)
            return left;
        return left.Length > right.Length ? left : right;
    }

    private static double[] MapKnots(ReadOnlySpan<double> source, ParameterInterval from, ParameterInterval to)
    {
        var knots = new double[source.Length];
        if (from == to)
            source.CopyTo(knots);
        else
        {
            SplineKnots.MapAffine(source, knots, from.Min, from.Max, to);
            SplineKnots.ValidateMappedKnots(source, knots);
        }
        return knots;
    }

    private static void AddInteriorMultiplicities(SortedDictionary<double, int> target, ReadOnlySpan<double> knots,
        int degree, int degreeIncrease)
    {
        var end = knots.Length - degree - 1;
        for (var i = degree + 1; i < end;)
        {
            var knot = knots[i];
            var next = i + 1;
            while (next < end && knots[next] == knot)
                next++;
            if (knots[degree] < knot && knot < knots[end])
            {
                // The degree increases while the lower continuity of the two factors controls the join.
                var count = next - i + degreeIncrease;
                target.TryGetValue(knot, out var previous);
                target[knot] = Math.Max(previous, count);
            }
            i = next;
        }
    }

    private static void ReadBezier<T>(ReadOnlySpan<double> knots, int degree, ReadOnlySpan<T> source,
        double start, double end, Span<T> coefficients, Span<T> work, Span<double> tuple)
        where T : struct, ISplineControl<T>
    {
        var locator = Math.Clamp(start, knots[degree], knots[knots.Length - degree - 1]);
        var first = SplineBasis.FindSpan(knots, degree, locator) - degree;
        var local = source.Slice(first, degree + 1);
        tuple = tuple[..degree];
        tuple.Fill(start);
        for (var i = 0; i <= degree; i++)
        {
            if (i > 0)
                tuple[degree - i] = end;
            local.CopyTo(work);
            coefficients[i] = SplineControlNet.Blossom(knots, first, tuple, work);
        }
    }
}
