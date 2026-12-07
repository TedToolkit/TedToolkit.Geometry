// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the knot and continuity queries in curve/projected_curve.rs.

namespace TedToolkit.Geometry;

public sealed partial class ProjectedCurve3d
{
    /// <summary>Gets the retained source knots and their multiplicities in parameter order.</summary>
    /// <param name="interval">An optional inclusive filter with finite, ordered endpoints.</param>
    /// <returns>Distinct authored knots. Domain boundaries without stored multiplicity carry zero.</returns>
    /// <remarks>Without a filter, stored exterior spline knots are included.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The filter is invalid.</exception>
    public (double Parameter, int Multiplicity)[] GetSourceKnots(ParameterInterval? interval = null)
    {
        if (interval is { } range && (range.HasNegativeLength || !double.IsFinite(range.Min) || !double.IsFinite(range.Max)))
            throw new ArgumentOutOfRangeException(nameof(interval));
        var knots = ReadKnots(SourceCurve);
        return interval is { } filter ? Array.FindAll(knots, knot => filter.Contains(knot.Parameter)) : knots;
    }

    /// <summary>Gets the sum of the multiplicities of the source knots.</summary>
    public int GetSourceKnotCount() => GetSourceKnots().Sum(knot => knot.Multiplicity);

    /// <summary>Classifies the source curve's two-sided continuity at its active knots.</summary>
    /// <param name="angleToleranceRadians">The angular tolerance for tangent and normal comparisons in [0, π].</param>
    /// <returns>The minimum interior continuity and the ordered classifications. The minimum is null without interior knots.</returns>
    /// <remarks>The classifications use the source geometry. Natural endpoints are marked discontinuous.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The angle tolerance is invalid.</exception>
    /// <exception cref="ArithmeticException">The source derivatives cannot be classified.</exception>
    public (CurveContinuity? MinimumInterior, (double Parameter, CurveContinuity Continuity)[] Knots) GetSourceKnotContinuities(
        double angleToleranceRadians = Math.PI / 180)
    {
        if (!(0 <= angleToleranceRadians && angleToleranceRadians <= Math.PI))
            throw new ArgumentOutOfRangeException(nameof(angleToleranceRadians));
        var source = SourceCurve;
        while (source is ProjectedCurve3d projected)
            source = projected.SourceCurve;
        var knots = new List<(double Parameter, CurveContinuity Continuity)>();
        CurveContinuity? minimum = null;
        foreach (var (parameter, _) in ReadKnots(source))
        {
            if (parameter < DomainStart || DomainEnd < parameter)
                continue;
            var continuity = default(CurveContinuity);
            if (DomainStart < parameter && parameter < DomainEnd)
            {
                var left = source.EvaluateJet(parameter, SplineKnotSide.Left);
                var right = source.EvaluateJet(parameter, SplineKnotSide.Right);
                if (!CurveContinuity.TryCompare(left, right, out continuity, angleToleranceRadians))
                    throw new ArithmeticException("The source limits cannot be classified in the available range.");
                minimum = minimum is { } previous
                    ? new(previous.Parametric < continuity.Parametric ? previous.Parametric : continuity.Parametric,
                        previous.Geometric < continuity.Geometric ? previous.Geometric : continuity.Geometric)
                    : continuity;
            }
            knots.Add((parameter, continuity));
        }
        return (minimum, knots.ToArray());
    }

    private static (double Parameter, int Multiplicity)[] ReadKnots(ICurve3d source) => source switch
    {
        BSplineCurve spline => ReadExpanded(spline.Knots),
        HomogeneousBSplineCurve spline => ReadExpanded(spline.Knots),
        BSplineCurve2d spline => ReadExpanded(spline.Knots),
        HomogeneousBSplineCurve2d spline => ReadExpanded(spline.Knots),
        Polyline3d line => ReadExpanded(line.ToBSplineCurve().Knots),
        LineSegment3d => [(0, 2), (1, 2)],
        HermiteCurve3d => [(0, 4), (1, 4)],
        CurveOnSurface trace => Array.ConvertAll(trace.GetBreaks(), item => (item.Parameter, item.CubicMultiplicity)),
        SurfaceIsoCurve3d iso => iso.GetKnots(),
        CompositeCurve3d composite => Array.ConvertAll(composite.GetKnots(), knot => (knot, 0)),
        OffsetCurve3d offset => offset.GetKnotsWithMultiplicity(),
        ProjectedCurve3d projected => projected.GetSourceKnots(),
        MappedParameterCurve3d mapped => ReadMapped(mapped),
        _ when double.IsFinite(source.DomainStart) && source.DomainStart < source.DomainEnd && double.IsFinite(source.DomainEnd) =>
            [(source.DomainStart, 0), (source.DomainEnd, 0)],
        _ => [],
    };

    private static (double Parameter, int Multiplicity)[] ReadExpanded(ReadOnlySpan<double> knots)
    {
        var result = new List<(double, int)>();
        for (var start = 0; start < knots.Length;)
        {
            var end = start + 1;
            while (end < knots.Length && knots[start] == knots[end])
                end++;
            result.Add((knots[start], end - start));
            start = end;
        }
        return result.ToArray();
    }

    private static (double Parameter, int Multiplicity)[] ReadMapped(MappedParameterCurve3d mapped)
    {
        var sourceKnots = ReadKnots(mapped.Source).ToDictionary(knot => knot.Parameter, knot => knot.Multiplicity);
        var result = new (double, int)[mapped.Map.MappedKnots.Length + 2];
        result[0] = Read(mapped.DomainStart);
        for (var i = 0; i < mapped.Map.MappedKnots.Length; i++)
            result[i + 1] = Read(mapped.Map.MappedKnots[i]);
        result[^1] = Read(mapped.DomainEnd);
        return result;

        (double, int) Read(double parameter) => (parameter, sourceKnots.GetValueOrDefault(mapped.Map.ToSource(parameter)));
    }
}
