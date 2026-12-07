// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts CurveFunction::refine and CurveFunction::deriv in SolidCore's nurbs/funcs_adv.rs.

namespace TedToolkit.Geometry;

public sealed partial class BSplineCurveFunction
{
    /// <summary>Inserts interior knots while retaining the parameterized function.</summary>
    /// <param name="insertions">Parameters in the open active domain, in any order. Each occurrence adds one copy.</param>
    /// <returns>The refined function, or this instance for an empty sequence.</returns>
    /// <exception cref="ArgumentException">An insertion lies outside the active domain or would exceed degree plus one copies.</exception>
    public BSplineCurveFunction InsertKnots(ReadOnlySpan<double> insertions)
    {
        if (insertions.IsEmpty)
            return this;
        foreach (var knot in insertions)
            if (!(_knots[Degree] < knot && knot < _knots[_coefficients.Length]))
                throw new ArgumentException("Every insertion must lie strictly inside the active domain.", nameof(insertions));
        var sorted = insertions.ToArray();
        Array.Sort(sorted);
        SplineKnots.ValidateCurveInsertions(_knots, Degree, sorted, Degree + 1, nameof(insertions));
        var values = new double[_coefficients.Length + sorted.Length];
        var knots = SplineKnots.RefineCurve(_knots, Degree, sorted, new ScalarRefinementControls(_coefficients, values));
        return new(Degree, values, knots);
    }

    /// <summary>Constructs the derivative function of the specified order over the complete knot interval.</summary>
    /// <param name="order">The derivative order, from zero through the degree. Zero returns this instance.</param>
    /// <exception cref="ArgumentOutOfRangeException">The order is outside the supported range.</exception>
    /// <exception cref="ArithmeticException">An interior knot of excessive multiplicity prevents a derivative spline,
    /// or a resulting coefficient exceeds the finite range.</exception>
    public BSplineCurveFunction Differentiate(int order = 1)
    {
        ArgumentOutOfRangeException.ThrowIfNegative(order);
        ArgumentOutOfRangeException.ThrowIfGreaterThan(order, Degree);
        if (order == 0)
            return this;

        var source = ClampContinuation(atStart: true).ClampContinuation(atStart: false);
        var work = ReadScaledControls(source._coefficients);
        for (var level = 1; level <= order; level++)
        {
            var factor = ScaledNumber.From(Degree - level + 1);
            for (var i = 0; i < work.Length - level; i++)
            {
                var width = source._knots[i + Degree + 1] - source._knots[i + level];
                if (!(width > 0))
                    throw new ArithmeticException("An interior knot has too many copies for the requested derivative.");
                work[i] = work[i + 1].Subtract(work[i]).Multiply(factor).Divide(ScaledNumber.From(width));
            }
        }
        var values = new double[work.Length - order];
        for (var i = 0; i < values.Length; i++)
            values[i] = SplineBasis.ToFiniteFunctionValue(work[i]);
        return new(Degree - order, values, source._knots.AsSpan(order, source._knots.Length - 2 * order));
    }

    private BSplineCurveFunction ClampContinuation(bool atStart)
    {
        var end = atStart ? _knots[0] : _knots[^1];
        if (end == _knots[atStart ? Degree : _coefficients.Length])
            return this;
        var (knots, first, count, firstInSpan, targetStart) = SplineKnots.PrepareEndpoint(_knots, Degree, end, atStart);
        var values = _coefficients.AsSpan(first, count).ToArray();
        var basis = ReadScaledControls(_coefficients.AsSpan(firstInSpan, Degree + 1));
        Span<ScaledNumber> work = Degree < 64 ? stackalloc ScaledNumber[Degree + 1] : new ScaledNumber[Degree + 1];
        for (var i = targetStart; i < targetStart + Degree; i++)
        {
            basis.AsSpan().CopyTo(work);
            var value = SplineControlNet.Blossom(_knots, firstInSpan, knots.AsSpan(i + 1, Degree), work);
            values[i] = SplineBasis.ToFiniteFunctionValue(value);
        }
        return new(Degree, values, knots);
    }

    private static ScaledNumber[] ReadScaledControls(ReadOnlySpan<double> coefficients)
    {
        var values = new ScaledNumber[coefficients.Length];
        for (var i = 0; i < coefficients.Length; i++)
            values[i] = ScaledNumber.From(coefficients[i]);
        return values;
    }

    private readonly struct ScalarRefinementControls(double[] source, double[] target) : SplineKnots.IRefinementControls
    {
        public void CopyFromSource(int index, int start, int count) => source.AsSpan(index, count).CopyTo(target.AsSpan(start));

        public void CopyWithinTarget(int index, int start) => target[start] = target[index];

        public void Blend(int index, double leftDistance, double rightDistance, double width)
        {
            if (leftDistance == 0)
            {
                target[index] = target[index + 1];
                return;
            }
            if (rightDistance == 0 || target[index] == target[index + 1])
                return;

            var left = ScaledNumber.From(target[index]).Multiply(ScaledNumber.From(leftDistance));
            var right = ScaledNumber.From(target[index + 1]).Multiply(ScaledNumber.From(rightDistance));
            target[index] = SplineBasis.ToFiniteFunctionValue(left.Add(right).Divide(ScaledNumber.From(width)));
        }
    }
}
