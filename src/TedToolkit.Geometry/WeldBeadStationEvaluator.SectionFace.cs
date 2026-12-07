// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the sampled section net in SolidCore's blend/foot_blend.rs. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A fitted weld face with the three longitudinal boundaries of its section.</summary>
/// <param name="Surface">The section face with U along the joint and V across the bead.</param>
/// <param name="FirstToe">The trace on the first support at V = 0.</param>
/// <param name="SecondToe">The trace on the second support at V = 1.</param>
/// <param name="Root">The root curve in the leader's own parameter.</param>
/// <param name="MaximumSampleDeviation">The largest observed deviation at midpoint stations.</param>
/// <param name="StationCount">The number of sections fitted by the final face.</param>
public sealed record WeldBeadSectionFace(BSplineSurface Surface, BSplineCurve FirstToe, BSplineCurve SecondToe,
    BSplineCurve Root, double MaximumSampleDeviation, int StationCount);

public sealed partial class WeldBeadStationEvaluator
{
    /// <summary>Fits a spline surface through sections along a weld joint span.</summary>
    /// <param name="span">The portion of the joint to fit in leader parameters.</param>
    /// <param name="firstLeg">The first toe's distance at the whole section.</param>
    /// <param name="secondLeg">The second toe's distance at the whole section.</param>
    /// <param name="sagitta">The signed arc height at the whole section.</param>
    /// <param name="tolerance">The finite positive model-space limit on sampled deviation.</param>
    /// <param name="face">The fitted surface and boundaries on success.</param>
    /// <param name="failure">The station or fitting stage that failed.</param>
    /// <param name="ramp">An optional shaped end whose interval is the fitted span.</param>
    /// <returns>True when the sampled root, toes and section midpoints meet the tolerance.</returns>
    /// <remarks>The reported deviation is sampled. Whole-span contact and clearance require separate proof.</remarks>
    public bool TryFitSectionFace(ParameterInterval span, double firstLeg, double secondLeg, double sagitta,
        double tolerance, [NotNullWhen(true)] out WeldBeadSectionFace? face, out WeldBeadStationFailure failure,
        WeldBeadEndRamp? ramp = null)
    {
        face = null;
        failure = new(WeldBeadStationRefusal.Fit);
        if (!(span.Min >= _leader.DomainStart && span.Max <= _leader.DomainEnd &&
                span.Length > 0 && double.IsFinite(span.Length) && tolerance > 0 && double.IsFinite(tolerance)) ||
            ramp is { } end && (end.Shape == WeldBeadEnd.Square ||
                new ParameterInterval(end.TipParameter, end.FullSectionParameter) != span))
            return false;

        var breaks = GetSectionBreaks(span, ramp.HasValue);
        var divisions = ramp.HasValue ? 4 : Math.Max(1, (3 + breaks.Length - 2) / (breaks.Length - 1));
        for (var round = 0; round < 9; round++, divisions *= 2)
        {
            var parameters = GetSectionParameters(breaks, divisions);
            var samples = new WeldBeadLocalSection[parameters.Length];
            WeldBeadStation? previous = null;
            for (var i = 0; i < parameters.Length; i++)
            {
                if (!TryEvaluateLocalSection(parameters[i], firstLeg, secondLeg, sagitta, out samples[i], out failure, ramp, previous))
                    return false;
                previous = samples[i].Station;
            }
            BSplineSurface surface;
            BSplineCurve root;
            try
            {
                surface = InterpolateSectionRows(parameters, samples, sagitta != 0);
                root = BSplineCurve.Interpolate(Array.ConvertAll(samples, sample => sample.Station.Root),
                    Array.ConvertAll(samples, sample => sample.Station.Parameter));
            }
            catch (ArithmeticException)
            {
                continue;
            }
            catch (ArgumentException)
            {
                break;
            }
            var deviation = 0d;
            for (var i = 1; i < parameters.Length; i++)
            {
                var mid = double.Lerp(parameters[i - 1], parameters[i], .5);
                if (!TryEvaluateLocalSection(mid, firstLeg, secondLeg, sagitta, out var sample, out failure, ramp,
                        samples[i - 1].Station))
                    return false;
                var station = sample.Station;
                deviation = Math.Max(deviation, root.Evaluate(station.Parameter).OffsetFrom(station.Root).Length);
                deviation = Math.Max(deviation, surface.Evaluate(mid, 0).OffsetFrom(station.First.Point).Length);
                deviation = Math.Max(deviation, surface.Evaluate(mid, 1).OffsetFrom(station.Second.Point).Length);
                var middle = sample.Section?.Evaluate(.5) ?? station.Root;
                deviation = Math.Max(deviation, surface.Evaluate(mid, .5).OffsetFrom(middle).Length);
            }
            if (deviation <= tolerance)
            {
                face = new(surface, surface.CreateIsoCurveAtV(0), surface.CreateIsoCurveAtV(1), root, deviation, samples.Length);
                failure = default;
                return true;
            }
        }
        failure = new(WeldBeadStationRefusal.Fit);
        return false;
    }

    private double[] GetSectionBreaks(ParameterInterval span, bool shaped)
    {
        ReadOnlySpan<double> source = shaped ? [] : _leader switch
        {
            BSplineCurve curve => curve.Knots,
            HomogeneousBSplineCurve curve => curve.Knots,
            _ => ReadOnlySpan<double>.Empty,
        };
        var breaks = new List<double> { span.Min };
        var margin = 1e-9 * span.Length;
        foreach (var knot in source)
            if (knot > breaks[^1] && knot > span.Min + margin && knot < span.Max - margin)
                breaks.Add(knot);
        breaks.Add(span.Max);
        return [.. breaks];
    }

    private static double[] GetSectionParameters(double[] breaks, int divisions)
    {
        var result = new double[checked((breaks.Length - 1) * divisions + 1)];
        for (var interval = 0; interval < breaks.Length - 1; interval++)
            for (var i = 0; i < divisions; i++)
                result[interval * divisions + i] = double.Lerp(breaks[interval], breaks[interval + 1], i / (double)divisions);
        result[^1] = breaks[^1];
        return result;
    }

    private static BSplineSurface InterpolateSectionRows(double[] parameters, WeldBeadLocalSection[] samples, bool rational)
    {
        const int degreeAlong = 3;
        var knots = BSplineCurve.AverageInterpolationKnots(parameters, degreeAlong, 0, 0);
        var system = new SplineCollocation(parameters.Length, degreeAlong, rational);
        Span<double> basis = stackalloc double[degreeAlong + 1];
        for (var row = 0; row < parameters.Length; row++)
        {
            var first = SplineBasis.Evaluate(knots, parameters[row], basis, []);
            for (var i = 0; i < basis.Length; i++)
                system.Set(row, first + i, basis[i]);
        }
        var width = rational ? 5 : 2;
        var points = new Point3d[samples.Length * width];
        var weights = rational ? new double[points.Length] : [];
        var solved = new Point3d[samples.Length];
        for (var column = 0; column < width; column++)
        {
            for (var row = 0; row < samples.Length; row++)
            {
                var section = samples[row].Section;
                var point = section is null ? samples[row].Station.Root :
                    rational && section.Degree == 1 ? section.Evaluate(column / 4d) : section.ControlPoints[column];
                var weightedSection = section ?? samples[row == 0 ? 1 : row - 1].Section;
                var weight = weightedSection is null || weightedSection.Weights.IsEmpty ? 1 : weightedSection.Weights[column];
                system.SetValue(row, point.OffsetFrom(default).Scale(weight), weight);
            }
            system.Solve(solved);
            for (var row = 0; row < samples.Length; row++)
            {
                points[row * width + column] = solved[row];
                if (rational)
                    weights[row * width + column] = system.Weights[row];
            }
        }
        ReadOnlySpan<double> transverseKnots = rational ? [0, 0, 0, .5, .5, 1, 1, 1] : [0, 0, 1, 1];
        return new(degreeAlong, rational ? 2 : 1, points, knots, transverseKnots, weights);
    }
}
