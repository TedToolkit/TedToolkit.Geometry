// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts ribbon from SolidCore's blend_corner/mixed/algebra.rs.

namespace TedToolkit.Geometry;

public sealed partial class HomogeneousBSplineCurve
{
    internal static HomogeneousBSplineCurve BuildCoonsRibbon(HomogeneousBSplineCurve curve, HomogeneousBSplineCurve direction,
        CoonsRibbonEndpoint start, CoonsRibbonEndpoint end, HomogeneousBSplineCurve? tangent)
    {
        ArgumentNullException.ThrowIfNull(curve);
        ArgumentNullException.ThrowIfNull(direction);
        if (curve.DomainStart != 0 || curve.DomainEnd != 1 || direction.DomainStart != 0 || direction.DomainEnd != 1 ||
            tangent is not null && (tangent.DomainStart != 0 || tangent.DomainEnd != 1))
            throw new ArgumentException("All Coons ribbon curves must have the domain [0, 1].");
        if (!start.Coefficients.IsFinite || !start.Derivatives.IsFinite || !end.Coefficients.IsFinite || !end.Derivatives.IsFinite)
            throw new ArgumentException("Coons ribbon coefficients and derivatives must be finite.");

        var scalar = new HomogeneousBSplineCurve(3,
            [new(start.Coefficients, 0), new(start.Coefficients.Add(start.Derivatives.Divide(3)), 0),
             new(end.Coefficients.Subtract(end.Derivatives.Divide(3)), 0), new(end.Coefficients, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        var spanDegree = Math.Max(curve.Degree, Math.Max(direction.Degree, tangent?.Degree ?? 0));
        var degree = checked(spanDegree + 3);
        var breaks = new SortedSet<double> { 0, 1 };
        AddBreaks(curve);
        AddBreaks(direction);
        if (tangent is not null)
            AddBreaks(tangent);
        var spans = breaks.ToArray();
        var count = (long)(spans.Length - 1) * degree + 1;
        if (count + degree + 1 > Array.MaxLength)
            throw new ArgumentException("The Coons ribbon exceeds the supported control count.");

        var positions = new ProjectiveControl[spanDegree + 1];
        var velocities = new ProjectiveControl[spanDegree + 1];
        var directions = new ProjectiveControl[spanDegree + 1];
        Span<ProjectiveControl> cubic = stackalloc ProjectiveControl[4];
        Span<double> factors = stackalloc double[4];
        var result = new HomogeneousPoint3d[(int)count];
        var knots = new double[(int)count + degree + 1];
        var positionCurve = curve.ElevateDegree(spanDegree);
        var directionCurve = direction.ElevateDegree(spanDegree);
        var tangentCurve = tangent?.ElevateDegree(spanDegree);
        for (var i = 0; i < spans.Length - 1; i++)
        {
            var lo = spans[i];
            var hi = spans[i + 1];
            positionCurve.ReadBezier(lo, hi, positions);
            directionCurve.ReadBezier(lo, hi, directions);
            scalar.ReadBezier(lo, hi, cubic);
            if (tangentCurve is null)
                DifferentiateRibbonSpan(positions, velocities, hi - lo);
            else
                tangentCurve.ReadBezier(lo, hi, velocities);

            for (var row = 0; row <= degree; row++)
            {
                var first = SplineControlNet.FillProductWeights(spanDegree, 3, row, factors, out var terms);
                var control = default(ProjectiveControl);
                for (var j = 0; j < terms; j++)
                {
                    var index = first + j;
                    var factor = cubic[row - index];
                    var term = positions[index].Scale(factor.X).Add(velocities[index].Scale(factor.Y))
                        .Add(directions[index].Scale(factor.Z));
                    control = control.Add(term.Scale(ScaledNumber.From(factors[j])));
                }
                var destination = i * degree + row;
                if (i == 0 || row != 0)
                    result[destination] = control.ToPoint();
                else
                    RequireContinuousRibbon(result[destination], control);
            }
            knots.AsSpan(1 + i * degree, degree).Fill(lo);
        }
        knots.AsSpan(knots.Length - degree - 1).Fill(1);
        return new(degree, result, knots);

        void AddBreaks(HomogeneousBSplineCurve source)
        {
            foreach (var knot in source.Knots)
                if (knot > 0 && knot < 1)
                    breaks.Add(knot);
        }
    }

    private static void DifferentiateRibbonSpan(ReadOnlySpan<ProjectiveControl> positions, Span<ProjectiveControl> velocities, double width)
    {
        var degree = positions.Length - 1;
        var inverseWidth = ScaledNumber.From(1).Divide(ScaledNumber.From(width));
        for (var i = 0; i <= degree; i++)
        {
            // Elevate the degree-(d-1) Bernstein derivative by one to use the same product basis as the position.
            var left = positions[i].Subtract(positions[Math.Max(i - 1, 0)]).Scale(ScaledNumber.From(i));
            var right = positions[Math.Min(i + 1, degree)].Subtract(positions[i]).Scale(ScaledNumber.From(degree - i));
            velocities[i] = left.Add(right).Scale(inverseWidth);
        }
    }

    private static void RequireContinuousRibbon(HomogeneousPoint3d left, ProjectiveControl right)
    {
        var first = ProjectiveControl.From(left);
        var scale = ScaledNumber.From(1).Add(first.SquaredNorm()).Add(right.SquaredNorm());
        if (!first.Subtract(right).SquaredNorm().MagnitudeWithin(scale.Multiply(ScaledNumber.From(1e-20))))
            throw new ArgumentException("The Coons transverse field is discontinuous at an interior knot.");
    }
}
