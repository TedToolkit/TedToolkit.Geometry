// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts curve_derivs_tm from SolidCore's blend/fillet_section/feet_tm.rs.

using Interval = TedToolkit.Geometry.RoundedInterval;
using Model = TedToolkit.Geometry.CubicTaylorModel;

namespace TedToolkit.Geometry;

/// <summary>The reason a one-span curve derivative enclosure could not be certified.</summary>
public enum SplineSpanEnclosureFailure
{
    /// <summary>The selected nonempty span does not cover the interval.</summary>
    NoSpanCoversInterval,
    /// <summary>The homogeneous weight was not proved positive on the whole interval.</summary>
    CurveWeightNotProvedPositive,
    /// <summary>The requested bound exceeds finite arithmetic.</summary>
    NonfiniteEnclosure,
}

public sealed partial class BSplineCurve
{
    /// <summary>Encloses the position or a derivative over a single polynomial piece using a cubic Taylor model.</summary>
    /// <param name="span">The index of the left knot of the selected piece. At a repeated knot this chooses the side.</param>
    /// <param name="interval">The closed parameter interval within that piece.</param>
    /// <param name="order">Zero for position, or one through three for derivatives in the original curve parameter.</param>
    /// <param name="enclosure">Conservative component bounds over the entire interval.</param>
    /// <param name="failure">The failed geometric or arithmetic condition on refusal.</param>
    /// <returns>True when all three components have finite certified bounds.</returns>
    public bool TryGetSpanDerivativeEnclosure(int span, ParameterInterval interval, int order, out Bounds3d enclosure,
        out SplineSpanEnclosureFailure? failure)
    {
        if (order is < 0 or > 3)
            throw new ArgumentOutOfRangeException(nameof(order));
        enclosure = default;
        failure = null;
        if (span < Degree || span >= _controlPoints.Length || _knots[span] >= _knots[span + 1] ||
            !interval.IsBounded || !(_knots[span] <= interval.Min && interval.Min <= interval.Max && interval.Max <= _knots[span + 1]))
        {
            failure = SplineSpanEnclosureFailure.NoSpanCoversInterval;
            return false;
        }
        var center = double.Lerp(interval.Min, interval.Max, .5);
        // Include both endpoints even if the representable midpoint is closer to one end.
        var halfWidth = Math.Max(((Interval)center).TightSubtract(interval.Min).High,
            ((Interval)interval.Max).TightSubtract(center).High);
        var localOrigin = _controlPoints[span - Degree];
        var derivatives = new Model[4, order + 1];
        var controls = new Interval[Degree + 1];
        var work = new Model[Degree + 1];
        for (var component = 0; component < 4; component++)
        {
            for (var i = 0; i <= Degree; i++)
            {
                var index = span - Degree + i;
                Interval w = _weights.Length == 0 ? 1 : _weights[index];
                var point = _controlPoints[index];
                controls[i] = component switch
                {
                    0 => ((Interval)point.X).TightSubtract(localOrigin.X).TightMultiply(w),
                    1 => ((Interval)point.Y).TightSubtract(localOrigin.Y).TightMultiply(w),
                    2 => ((Interval)point.Z).TightSubtract(localOrigin.Z).TightMultiply(w),
                    _ => w,
                };
            }
            for (var d = 0; d <= Math.Min(order, Degree); d++)
            {
                var degree = Degree - d;
                for (var j = 0; j <= degree; j++) work[j] = Model.Affine(controls[j]);
                for (var r = 1; r <= degree; r++)
                for (var j = degree; j >= r; j--)
                {
                    var left = span - degree + j;
                    var denominator = ((Interval)_knots[left + degree - r + 1]).TightSubtract(_knots[left]);
                    var reciprocal = ((Interval)1).TightDivide(denominator);
                    var alpha = Model.Affine(((Interval)center).TightSubtract(_knots[left]), halfWidth).Scale(reciprocal);
                    work[j] = work[j - 1] + (work[j] - work[j - 1]) * alpha;
                }
                derivatives[component, d] = work[degree];
                if (degree == 0 || d == order) break;
                // The derivative polygon uses the knot vector with one endpoint removed at each differentiation.
                for (var j = 0; j < degree; j++)
                {
                    var first = span - Degree + j;
                    var spanWidth = ((Interval)_knots[first + Degree + 1]).TightSubtract(_knots[first + d + 1]);
                    controls[j] = controls[j + 1].TightSubtract(controls[j]).TightMultiply(((Interval)degree).TightDivide(spanWidth));
                }
            }
        }

        if (!derivatives[3, 0].TryPositiveReciprocal(out var inverse))
        {
            failure = SplineSpanEnclosureFailure.CurveWeightNotProvedPositive;
            return false;
        }
        Span<Interval> bounds = stackalloc Interval[3];
        for (var c = 0; c < 3; c++)
        {
            for (var d = 0; d <= order; d++)
            {
                var value = derivatives[c, d];
                for (var j = 1; j <= d; j++)
                {
                    var binomial = j == d ? 1 : d; // d <= 3
                    value -= (derivatives[3, j] * derivatives[c, d - j]).Scale(binomial);
                }
                derivatives[c, d] = value * inverse;
            }
            bounds[c] = derivatives[c, order].Range();
            if (order == 0)
                bounds[c] = bounds[c].TightAdd(c == 0 ? localOrigin.X : c == 1 ? localOrigin.Y : localOrigin.Z);
            if (!bounds[c].IsFinite)
            {
                failure = SplineSpanEnclosureFailure.NonfiniteEnclosure;
                return false;
            }
        }
        enclosure = new(bounds[0].Low, bounds[1].Low, bounds[2].Low, bounds[0].High, bounds[1].High, bounds[2].High);
        return true;
    }
}
