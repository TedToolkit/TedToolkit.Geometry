// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts c1 in SolidCore's blend_corner/mixed/algebra.rs.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    // Reparameterize each Bézier span by a projective map. The first curve
    // determines the widths and maps shared by the parameter and field curves.
    internal HomogeneousBSplineCurve[] AlignContinuity(ReadOnlySpan<HomogeneousBSplineCurve> companions)
    {
        if (Degree == 0)
            throw new ArgumentException("The guide curve must have a positive degree.");
        var curves = new HomogeneousBSplineCurve[1 + companions.Length];
        curves[0] = this;
        companions.CopyTo(curves.AsSpan(1));
        var cuts = new SortedSet<double> { DomainStart, DomainEnd };
        foreach (var curve in curves)
        {
            if (curve.DomainStart != DomainStart || curve.DomainEnd != DomainEnd)
                throw new ArgumentException("The guide and all companion curves must share the same parameter domain.", nameof(companions));
            var degree = curve.Degree;
            foreach (var knot in curve.Knots.Slice(degree, curve.ControlPoints.Length - degree + 1))
                cuts.Add(knot);
        }

        var breaks = cuts.ToArray();
        if (breaks.Length == 2)
            return curves;
        var widths = new ScaledNumber[breaks.Length - 1];
        var spans = new ProjectiveControl[curves.Length][][];
        for (var i = 0; i < curves.Length; i++)
            spans[i] = new ProjectiveControl[widths.Length][];

        var one = ScaledNumber.From(1);
        var degreeFactor = ScaledNumber.From(Degree);
        var gauges = new ScaledNumber[curves.Length];
        Array.Fill(gauges, one);
        for (var span = 0; span < widths.Length; span++)
        {
            var lo = breaks[span];
            var hi = breaks[span + 1];
            for (var i = 0; i < curves.Length; i++)
            {
                var points = new ProjectiveControl[curves[i].Degree + 1];
                curves[i].ReadBezier(lo, hi, points);
                spans[i][span] = points;
            }
            if (span == 0)
            {
                widths[span] = ScaledNumber.From(hi).Subtract(ScaledNumber.From(lo));
                continue;
            }

            var prev = spans[0][span - 1];
            var guide = spans[0][span];
            var join = guide[0].Scale(gauges[0]);
            if (!ControlsMeet(prev[^1], join))
                throw new ArithmeticException("The guide curve has a positional break.");
            var incoming = prev[^1].Subtract(prev[^2]).Scale(degreeFactor.Divide(widths[span - 1]));
            var outgoing = guide[1].Subtract(guide[0]).Scale(degreeFactor.Multiply(gauges[0]));
            var (tangent, weight) = DecomposeTrimTangent(incoming, outgoing, join);
            var denominator = degreeFactor.Multiply(tangent).Subtract(weight);
            if (!(tangent.Significand > 0 && denominator.Significand > 0))
                throw new ArithmeticException("The guide tangent cannot be aligned by an increasing projective map.");
            var width = degreeFactor.Divide(denominator);
            widths[span] = width;
            var factor = tangent.Multiply(width);
            for (var i = 0; i < curves.Length; i++)
            {
                var points = spans[i][span];
                var gauge = gauges[i];
                for (var j = 0; j < points.Length; j++)
                {
                    points[j] = points[j].Scale(gauge);
                    if (j + 1 < points.Length)
                        gauge = gauge.Multiply(factor);
                }
                gauges[i] = gauge;
            }
        }

        var total = default(ScaledNumber);
        foreach (var width in widths)
            total = total.Add(width);
        var range = new ParameterInterval(DomainStart, DomainEnd);
        var elapsed = default(ScaledNumber);
        for (var i = 1; i < breaks.Length - 1; i++)
        {
            elapsed = elapsed.Add(widths[i - 1]);
            breaks[i] = range.Evaluate(elapsed.Divide(total).ToDouble());
            if (!(breaks[i] > breaks[i - 1] && breaks[i] < DomainEnd))
                throw new ArithmeticException("Aligned trim spans cannot be resolved on the parameter interval.");
        }
        for (var i = 0; i < curves.Length; i++)
            curves[i] = JoinAlignedSpans(spans[i], breaks, curves[i].Degree);
        return curves;
    }

    private static (ScaledNumber Tangent, ScaledNumber Weight) DecomposeTrimTangent(ProjectiveControl incoming,
        ProjectiveControl outgoing, ProjectiveControl join)
    {
        // Orthogonalize against the common endpoint to avoid squaring the condition number.
        var norm = join.SquaredNorm();
        if (norm.IsZero)
            throw new ArithmeticException("The guide join has no homogeneous position.");
        var weight = Dot(outgoing, join).Divide(norm);
        var independent = outgoing.Subtract(join.Scale(weight));
        var independentNorm = independent.SquaredNorm();
        if (independentNorm.IsZero)
            throw new ArithmeticException("The guide join is stationary.");
        var tangent = Dot(incoming, independent).Divide(independentNorm);
        return (tangent, Dot(incoming, join).Divide(norm).Subtract(tangent.Multiply(weight)));

        static ScaledNumber Dot(ProjectiveControl a, ProjectiveControl b) =>
            a.X.Multiply(b.X).Add(a.Y.Multiply(b.Y)).Add(a.Z.Multiply(b.Z)).Add(a.Weight.Multiply(b.Weight));
    }

    private static HomogeneousBSplineCurve JoinAlignedSpans(ProjectiveControl[][] spans, double[] breaks, int degree)
    {
        var points = new List<HomogeneousPoint3d>();
        var knots = new List<double>();
        for (var i = 0; i < spans.Length; i++)
        {
            var span = spans[i];
            var first = i != 0 && ControlsMeet(spans[i - 1][^1], span[0]) ? 1 : 0;
            for (var j = first; j < span.Length; j++)
            {
                points.Add(span[j].ToPoint());
                knots.Add(breaks[i]);
            }
        }
        for (var j = 0; j <= degree; j++)
            knots.Add(breaks[^1]);
        return new(degree, points.ToArray(), knots.ToArray());
    }

    private static bool ControlsMeet(ProjectiveControl first, ProjectiveControl second) =>
        first.Subtract(second).SquaredNorm().MagnitudeWithin(
            first.SquaredNorm().Add(second.SquaredNorm()).Multiply(ScaledNumber.From(1e-24)));
}
