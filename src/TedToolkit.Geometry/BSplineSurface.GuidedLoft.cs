// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the rail and section interpolation in N_CreateSkinSrfBoundaryContinuity, USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    /// <summary>Interpolates ordered spline sections between one or two exact boundary rails.</summary>
    /// <param name="sections">At least two sections, all oriented from the minimum to the maximum transverse parameter.</param>
    /// <param name="sectionParameters">One increasing site per section in the common rail domain, including both ends.</param>
    /// <param name="minimumRail">The rail through the start of each section, if supplied.</param>
    /// <param name="maximumRail">The rail through the end of each section, if supplied.</param>
    /// <param name="axis">The surface parameter that advances from one section to the next.</param>
    /// <param name="degree">The requested positive interpolation degree, or the highest rail degree by default.</param>
    /// <param name="loftKnots">Optional expanded clamped knots for the interpolation before aligning rails.</param>
    /// <param name="intersectionTolerance">The maximum Cartesian distance between a rail and a section corner at its site.</param>
    /// <returns>A clamped surface interpolating the sections, with each supplied rail as an exact boundary.</returns>
    /// <remarks>
    /// The interpolation degree is limited by the number of sections. The result may have a higher degree
    /// or extra knots to represent the rails. Sections with differing active intervals are affinely mapped
    /// to [0, 1]. Rational section controls are rescaled in homogeneous space to match the rail denominators
    /// while preserving the section parameterization. At each corner the rail supplies the position.
    /// </remarks>
    /// <exception cref="ArgumentException">The sections, rails, sites, or knots are inconsistent.</exception>
    /// <exception cref="ArithmeticException">The interpolation is singular or the control net cannot be represented.</exception>
    public static BSplineSurface CreateLoftWithRails(ReadOnlySpan<BSplineCurve> sections,
        ReadOnlySpan<double> sectionParameters, BSplineCurve? minimumRail = null, BSplineCurve? maximumRail = null,
        SurfaceParameterAxis axis = SurfaceParameterAxis.U, int? degree = null, ReadOnlySpan<double> loftKnots = default,
        double intersectionTolerance = LoftModelTolerance)
    {
        if (minimumRail is null && maximumRail is null)
            throw new ArgumentException("A guided loft requires at least one rail.", nameof(minimumRail));
        return CreateLoftWithBoundaryContinuity(sections, sectionParameters, minimumRail, maximumRail,
            loftKnots: loftKnots, options: new(axis, degree, intersectionTolerance));
    }

    private static (BSplineCurve[] Sections, (double Start, double End)[] Scales) PrepareGuidedLoftSections(
        ReadOnlySpan<BSplineCurve> sections, ReadOnlySpan<double> sectionParameters, BSplineCurve? minimumRail,
        BSplineCurve? maximumRail, double intersectionTolerance)
    {
        var prepared = BSplineCurve.MakeCompatible(sections, knotTolerance: 0);
        SplineBasis.ValidateKnots(prepared[0].Knots, prepared[0].Degree, prepared[0].ControlPoints.Length, nameof(sections));
        var scales = new (double Start, double End)[prepared.Length];
        if (minimumRail is null && maximumRail is null)
        {
            Array.Fill(scales, (1d, 1d));
            return (prepared, scales);
        }
        var multiplyByLinear = false;
        for (var i = 0; i < prepared.Length; i++)
        {
            var profile = prepared[i];
            var start = GetLoftRailScale(minimumRail, profile, sectionParameters[i], 0, intersectionTolerance);
            var end = GetLoftRailScale(maximumRail, profile, sectionParameters[i], profile.ControlPoints.Length - 1,
                intersectionTolerance);
            if (minimumRail is not null && maximumRail is not null &&
                Math.Abs(start - end) <= Math.ScaleB(Math.Max(start, end), -49))
                end = start;
            scales[i] = (minimumRail is null ? end : start, maximumRail is null ? start : end);
            multiplyByLinear |= scales[i].Start != scales[i].End;
        }
        for (var i = 0; i < prepared.Length; i++)
            prepared[i] = ScaleLoftSection(prepared[i], scales[i].Start, scales[i].End, multiplyByLinear);

        return (prepared, scales);
    }

    private static BSplineCurve? PrepareLoftRail(BSplineCurve? rail, ReadOnlySpan<double> sites, string name)
    {
        if (rail is null)
            return null;
        if (rail.DomainStart != sites[0] || rail.DomainEnd != sites[^1])
            throw new ArgumentException("The rail domain must span the section sites.", name);
        var clamped = rail.Extract(new(sites[0], sites[^1]));
        SplineBasis.ValidateKnots(clamped.Knots, clamped.Degree, clamped.ControlPoints.Length, name);
        return clamped;
    }

    private static double GetLoftRailScale(BSplineCurve? rail, BSplineCurve section, double site, int index, double tolerance)
    {
        if (rail is null)
            return 1;
        if (rail.Evaluate(site).OffsetFrom(section.ControlPoints[index]).Length > tolerance)
            throw new ArgumentException("Each rail must meet every corresponding section corner.", "sections");
        var denominator = 1d;
        if (!rail.Weights.IsEmpty)
        {
            Span<double> basis = rail.Degree < 64 ? stackalloc double[rail.Degree + 1] : new double[rail.Degree + 1];
            var first = SplineBasis.Evaluate(rail.Knots, site, basis, []);
            denominator = 0;
            for (var i = 0; i < basis.Length; i++)
                denominator += basis[i] * rail.Weights[first + i];
        }
        var scale = denominator / LoftControlWeight(section, index);
        if (!(scale > 0 && double.IsFinite(scale)))
            throw new ArithmeticException("A section cannot match its rail with a finite positive weight scale.");
        return scale;
    }

    private static double LoftControlWeight(BSplineCurve curve, int index) =>
        curve.Weights.IsEmpty ? 1 : curve.Weights[index];

    private static BSplineCurve ScaleLoftSection(BSplineCurve section, double start, double end, bool multiplyByLinear)
    {
        if (!multiplyByLinear)
        {
            if (start == 1)
                return section;
            var scaled = new double[section.ControlPoints.Length];
            for (var i = 0; i < scaled.Length; i++)
                scaled[i] = MultiplyLoftWeight(LoftControlWeight(section, i), start);
            return new(section.Degree, section.ControlPoints, section.Knots, scaled);
        }

        // Multiply the homogeneous polynomial on each span by the affine scale.
        // Its Cartesian quotient is the original section, including its parameterization.
        var degree = section.Degree + 1;
        var width = section.DomainEnd - section.DomainStart;
        var refined = section.RefinePointQuerySpans(new(section.DomainStart, section.DomainEnd));
        var points = new List<Point3d>();
        var weights = new List<double>();
        var knots = new List<double>();
        for (var span = section.Degree; span < refined.ControlPoints.Length; span++)
        {
            var a = refined.Knots[span];
            var b = refined.Knots[span + 1];
            if (a == b)
                continue;
            var left = double.Lerp(start, end, (a - section.DomainStart) / width);
            var right = double.Lerp(start, end, (b - section.DomainStart) / width);
            var offset = span - section.Degree;
            var first = points.Count == 0 ? 0 : 1;
            if (first == 0)
                for (var j = 0; j <= degree; j++)
                    knots.Add(a);
            for (var j = first; j <= degree; j++)
            {
                var p = offset + Math.Min(j, degree - 1);
                var q = offset + Math.Max(j - 1, 0);
                var (point, weight) = SplineControlNet.BlendCartesian(refined.ControlPoints[p], refined.ControlPoints[q],
                    MultiplyLoftWeight(LoftControlWeight(refined, p), left),
                    MultiplyLoftWeight(LoftControlWeight(refined, q), right), degree - j, j, degree);
                points.Add(point);
                weights.Add(weight);
            }
            for (var j = 0; j < degree; j++)
                knots.Add(b);
        }
        knots.Add(section.DomainEnd);
        return new(degree, CollectionsMarshal.AsSpan(points), CollectionsMarshal.AsSpan(knots), CollectionsMarshal.AsSpan(weights));
    }

    private static double MultiplyLoftWeight(double weight, double scale)
    {
        var product = weight * scale;
        return product > 0 && double.IsFinite(product) ? product :
            throw new ArithmeticException("A scaled section weight exceeds the finite positive range.");
    }

    private static BSplineSurface FitLoftRailColumns(BSplineCurve[] sections, ReadOnlySpan<double> parameters,
        double[] knots, int fitDegree, int degree, BSplineCurve? minimumRail, BSplineCurve? maximumRail,
        ReadOnlySpan<HomogeneousPoint3d> start, ReadOnlySpan<HomogeneousPoint3d> end)
    {
        var first = sections[0];
        var acrossCount = first.ControlPoints.Length;
        var rational = minimumRail is { Weights.IsEmpty: false } || maximumRail is { Weights.IsEmpty: false } ||
            Array.Exists(sections, static section => !section.Weights.IsEmpty) ||
            HasLoftWeightDerivative(start) || HasLoftWeightDerivative(end);
        var offset = start.IsEmpty ? 0 : 1;
        var solved = new Point3d[parameters.Length + offset + (end.IsEmpty ? 0 : 1)];
        var basis = new BSplineCurve(fitDegree, solved, knots).ElevateDegree(degree);
        var curves = new List<BSplineCurve> { basis };
        if (minimumRail is not null)
            curves.Add(minimumRail.ElevateDegree(degree));
        if (maximumRail is not null)
            curves.Add(maximumRail.ElevateDegree(degree));
        var (common, edits) = BSplineCurve.PlanKnotAlignment(curves.ToArray(), degree, tolerance: 0);
        var count = common.Length - degree - 1;
        if ((long)count * acrossCount > Array.MaxLength)
            throw new ArgumentException("The guided loft grid would exceed the supported array size.", nameof(sections));

        var net = new Point3d[count * acrossCount];
        var weights = rational ? new double[net.Length] : [];
        var fit = CreateLoftCollocation(parameters, knots, fitDegree, rational, !start.IsEmpty, !end.IsEmpty);
        var startFactor = (knots[fitDegree + 1] - knots[1]) / fitDegree;
        var endFactor = (knots[^2] - knots[solved.Length - 1]) / fitDegree;
        for (var j = 0; j < acrossCount; j++)
        {
            BSplineCurve column;
            if ((j == 0 && minimumRail is not null) || (j == acrossCount - 1 && maximumRail is not null))
            {
                var railIndex = j == 0 ? 1 : curves.Count - 1;
                column = curves[railIndex].ApplyKnotAlignment(edits[railIndex], common, rational: false, "rails");
            }
            else
            {
                SetLoftValue(fit, 0, first, j);
                for (var i = 1; i < sections.Length - 1; i++)
                    SetLoftValue(fit, i + offset, sections[i], j);
                SetLoftValue(fit, solved.Length - 1, sections[^1], j);
                if (!start.IsEmpty)
                    fit.SetValue(1, start[j].Numerator.Scale(startFactor), start[j].Weight * startFactor);
                if (!end.IsEmpty)
                    fit.SetValue(solved.Length - 2, end[j].Numerator.Scale(endFactor), end[j].Weight * endFactor);
                fit.Solve(solved);
                column = new BSplineCurve(fitDegree, solved, knots, fit.Weights).ElevateDegree(degree)
                    .ApplyKnotAlignment(edits[0], common, rational: false, nameof(knots));
            }
            for (var i = 0; i < count; i++)
            {
                var index = i * acrossCount + j;
                net[index] = column.ControlPoints[i];
                if (rational)
                    weights[index] = LoftControlWeight(column, i);
            }
        }
        return new(degree, first.Degree, net, common, first.Knots, weights);
    }

    private static bool HasLoftWeightDerivative(ReadOnlySpan<HomogeneousPoint3d> controls)
    {
        foreach (var control in controls)
            if (control.Weight != 0)
                return true;
        return false;
    }
}
