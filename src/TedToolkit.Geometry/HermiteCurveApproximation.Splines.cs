// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts rational Bézier derivative bounds and position slack in solidcore/src/develop/hermite.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    internal ImmutableArray<HermiteSmoothSpan> GetHermiteSpans(ParameterInterval parameters)
    {
        // These are the admitted control-net limits of the pinned Bézier decomposition.
        const int maximumDegree = 16;
        const int maximumKnotCount = 1 << 14;
        const double maximumCoordinate = 1e12;
        if (Degree is < 1 or > maximumDegree || _knots.Length + 2 * Degree > maximumKnotCount)
            return [];
        for (var i = Degree + 1; i + Degree < _controls.Length; i++)
            if (_knots[i] > DomainStart && _knots[i] < DomainEnd && _knots[i] == _knots[i + Degree])
                return [];
        var longest = 0d;
        var heaviest = 0d;
        foreach (var control in _controls)
        {
            if (!(control.Weight >= HermiteCurveApproximation.MinimumNormal && control.TryGetCartesianPoint(out var point)) ||
                point.OffsetFrom(default).MaximumMagnitude > maximumCoordinate)
                return [];
            longest = Math.Max(longest, control.Numerator.Length);
            heaviest = Math.Max(heaviest, Math.Abs(control.Weight));
        }

        var spans = ImmutableArray.CreateBuilder<HermiteSmoothSpan>();
        var valid = true;
        VisitBezierSpans(parameters, reversed: false, (controls, span) =>
        {
            var piece = new HomogeneousPoint3d[controls.Length];
            for (var i = 0; i < piece.Length; i++)
                piece[i] = controls[i].ToPoint();
            if (HermiteCurveApproximation.CreateBezierSpan(piece, span, longest, heaviest) is { } bounded)
                spans.Add(bounded);
            else
                valid = false;
        });
        return valid ? spans.ToImmutable() : [];
    }
}

public static partial class HermiteCurveApproximation
{
    internal static HermiteSmoothSpan? CreateBezierSpan(HomogeneousPoint3d[] controls, ParameterInterval span,
        double sourceLongest, double sourceHeaviest)
    {
        if (!(controls[0].Weight > MinimumNormal && controls[0].TryGetCartesianPoint(out var first)))
            return null;
        var degree = controls.Length - 1;
        var width = span.Length;
        var center = first.OffsetFrom(default);
        var centerLength = center.Length;
        var weighted = new Vector3d[controls.Length];
        var weights = new double[controls.Length];
        var leastWeight = double.PositiveInfinity;
        var greatestWeight = 0d;
        var largestNumerator = 0d;
        var maxPosition = 0d;
        var reach = 0d;
        for (var i = 0; i < controls.Length; i++)
        {
            var control = controls[i];
            if (!(control.Weight > MinimumNormal && control.TryGetCartesianPoint(out var point)))
                return null;
            weighted[i] = control.Numerator.Subtract(center.Scale(control.Weight));
            weights[i] = control.Weight;
            leastWeight = Math.Min(leastWeight, control.Weight);
            greatestWeight = Math.Max(greatestWeight, control.Weight);
            largestNumerator = Math.Max(largestNumerator, control.Numerator.Length + centerLength * control.Weight);
            maxPosition = Math.Max(maxPosition, point.OffsetFrom(default).Length);
            reach = Math.Max(reach, point.OffsetFrom(first).Length);
        }
        leastWeight -= Rounding * greatestWeight;
        if (!(leastWeight > 0 && double.IsFinite(width) && double.IsFinite(largestNumerator) && double.IsFinite(reach)))
            return null;

        Span<ScaledNumber> numeratorRates = stackalloc ScaledNumber[4];
        Span<ScaledNumber> weightRates = stackalloc ScaledNumber[4];
        numeratorRates.Clear();
        weightRates.Clear();
        var falling = 1d;
        var widthPower = ScaledNumber.From(1);
        var widthFactor = ScaledNumber.From(width);
        for (var order = 1; order <= Math.Min(4, degree); order++)
        {
            var maxNumerator = 0d;
            var maxWeight = 0d;
            for (var i = 0; i < controls.Length - order; i++)
            {
                weighted[i] = weighted[i + 1].Subtract(weighted[i]);
                weights[i] = weights[i + 1] - weights[i];
                maxNumerator = Math.Max(maxNumerator, weighted[i].Length);
                maxWeight = Math.Max(maxWeight, Math.Abs(weights[i]));
            }
            falling *= degree + 1 - order;
            if (!double.IsFinite(maxNumerator))
                return null;
            widthPower = widthPower.Multiply(widthFactor);
            var scale = ScaledNumber.From(falling).Divide(widthPower);
            var allowance = ScaledNumber.From((1 << order) * Rounding);
            numeratorRates[order - 1] = scale.Multiply(ScaledNumber.From(maxNumerator).Add(allowance.Multiply(ScaledNumber.From(largestNumerator))));
            weightRates[order - 1] = scale.Multiply(ScaledNumber.From(maxWeight).Add(allowance.Multiply(ScaledNumber.From(greatestWeight))));
        }

        // Solve the Leibniz identity for the derivatives of the quotient.
        Span<ScaledNumber> rates = stackalloc ScaledNumber[5];
        rates[0] = ScaledNumber.From(reach + Rounding * (centerLength + maxPosition));
        var weight = ScaledNumber.From(leastWeight);
        for (var order = 1; order <= 4; order++)
        {
            var sum = numeratorRates[order - 1];
            var binomial = 1;
            for (var j = 1; j <= order; j++)
            {
                binomial = binomial * (order - j + 1) / j;
                sum = sum.Add(weightRates[j - 1].Multiply(ScaledNumber.From(binomial)).Multiply(rates[order - j]));
            }
            rates[order] = sum.Divide(weight).Multiply(ScaledNumber.From(1 + Rounding));
        }
        var slack = 5 * degree * Rounding * (sourceLongest + maxPosition * sourceHeaviest) / leastWeight * (1 + Rounding);
        return new(span, new(ToBound(rates[1]), ToBound(rates[2]), ToBound(rates[3]), ToBound(rates[4])), slack, Evaluate);

        (Point3d Point, Vector3d Derivative) Evaluate(double parameter)
        {
            Span<HomogeneousPoint3d> level = controls.Length <= 32
                ? stackalloc HomogeneousPoint3d[controls.Length] : new HomogeneousPoint3d[controls.Length];
            controls.CopyTo(level);
            var u = (parameter - span.Min) / width;
            var rate = default(HomogeneousPoint3d);
            for (var count = level.Length; count > 1; count--)
            {
                if (count == 2)
                    rate = new(level[1].Numerator.Subtract(level[0].Numerator).Scale(degree / width),
                        (level[1].Weight - level[0].Weight) * (degree / width));
                for (var i = 0; i < count - 1; i++)
                    level[i] = new(level[i].Numerator.Scale(1 - u).Add(level[i + 1].Numerator.Scale(u)),
                        level[i].Weight * (1 - u) + level[i + 1].Weight * u);
            }
            var point = level[0].Numerator.Divide(level[0].Weight);
            var derivative = rate.Numerator.Divide(level[0].Weight).Subtract(point.Scale(rate.Weight / level[0].Weight));
            return (point.AsPoint(), derivative);
        }
    }
}
