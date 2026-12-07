// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts unit_weights in SolidCore's blend_corner/mixed/algebra.rs.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    // A positive scalar factor changes the endpoint weights while preserving the projected curve.
    internal HomogeneousBSplineCurve NormalizeEndpointWeights()
    {
        if (Degree == 0)
            throw new ArgumentException("Endpoint weight normalization requires a positive-degree boundary.");

        var start = SplineBasis.FindSpan(_knots, Degree, DomainStart, SplineKnotSide.Right);
        var end = SplineBasis.FindSpan(_knots, Degree, DomainEnd, SplineKnotSide.Left);
        var bezier = new ProjectiveControl[Degree + 1];
        ReadBezier(DomainStart, _knots[start + 1], bezier);
        var w0 = bezier[0].Weight;
        var dw0 = Rate(bezier[0].Weight, bezier[1].Weight, DomainStart, _knots[start + 1]);
        ReadBezier(_knots[end], DomainEnd, bezier);
        var w1 = bezier[^1].Weight;
        var dw1 = Rate(bezier[^2].Weight, bezier[^1].Weight, _knots[end], DomainEnd);
        if (!(w0.Significand > 0 && w1.Significand > 0))
            throw new ArgumentException("The boundary must have positive weights at its ends.");
        if (Math.Abs(w0.ToDouble() - 1) < 1e-15 && Math.Abs(w1.ToDouble() - 1) < 1e-15 &&
            Math.Abs(dw0.ToDouble()) < 1e-15 && Math.Abs(dw1.ToDouble()) < 1e-15)
            return this;

        var one = ScaledNumber.From(1);
        var d0 = one.Divide(w0);
        var d1 = one.Divide(w1);
        var a = d0.ToDouble();
        var b = d1.ToDouble();
        if (!(double.IsFinite(a) && a > 0 && double.IsFinite(b) && b > 0))
            throw new ArithmeticException("A reciprocal endpoint weight is outside the finite range.");

        var thirdWidth = ScaledNumber.From(DomainEnd).Subtract(ScaledNumber.From(DomainStart)).Divide(ScaledNumber.From(3));
        var innerA = d0.Subtract(dw0.Multiply(thirdWidth).Multiply(d0).Multiply(d0)).ToDouble();
        var innerB = d1.Add(dw1.Multiply(thirdWidth).Multiply(d1).Multiply(d1)).ToDouble();
        if (Degree <= 10 && innerA > 0 && double.IsFinite(innerA) && innerB > 0 && double.IsFinite(innerB))
            return ApplyCubicEndpointWeights(a, innerA, innerB, b);

        // The affine factor retains room for a cubic ribbon on high-degree boundary spans.
        return ClampEndpoint(atStart: true).ClampEndpoint(atStart: false).MultiplyByAffine(a, b);

        ScaledNumber Rate(ScaledNumber left, ScaledNumber right, double lo, double hi) =>
            right.Subtract(left).Multiply(ScaledNumber.From(Degree))
                .Divide(ScaledNumber.From(hi).Subtract(ScaledNumber.From(lo)));
    }

    private HomogeneousBSplineCurve ApplyCubicEndpointWeights(double a, double b, double c, double d)
    {
        var range = new ParameterInterval(DomainStart, DomainEnd);
        var weight = new HomogeneousBSplineCurve(3,
            [new(default, a), new(default, b), new(default, c), new(default, d)],
            [range.Min, range.Min, range.Min, range.Min, range.Max, range.Max, range.Max, range.Max]);
        var spans = new List<ProjectiveControl[]>();
        var breaks = new List<double> { range.Min };
        var degree = Degree + 3;
        VisitBezierSpans(range, reversed: false, (source, span) =>
        {
            Span<ProjectiveControl> factor = stackalloc ProjectiveControl[4];
            Span<double> blend = stackalloc double[4];
            weight.ReadBezier(span.Min, span.Max, factor);
            var product = new ProjectiveControl[degree + 1];
            for (var i = 0; i < product.Length; i++)
            {
                var first = SplineControlNet.FillProductWeights(Degree, 3, i, blend, out var count);
                for (var j = 0; j < count; j++)
                {
                    var index = first + j;
                    product[i] = product[i].Add(source[index].Scale(factor[i - index].Weight.Multiply(ScaledNumber.From(blend[j]))));
                }
            }
            spans.Add(product);
            breaks.Add(span.Max);
        });
        return JoinAlignedSpans(spans.ToArray(), breaks.ToArray(), degree);
    }
}
