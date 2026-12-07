// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts the cross-boundary derivative conditions in N_CreateSkinSrfBoundaryContinuity, USD BRep v1.0.2.

using System.Runtime.InteropServices;

namespace TedToolkit.Geometry;

/// <summary>Constrains the first partial along the loft axis at one end section.</summary>
/// <param name="Field">A spline of numerator and weight derivatives in the end section's homogeneous scale.</param>
/// <param name="Kind">Fixed derivative (C1) or a positively rescaled tangent field (G1).</param>
public sealed record SurfaceLoftBoundaryConstraint(HomogeneousBSplineCurve Field,
    SplineEndpointConstraintKind Kind = SplineEndpointConstraintKind.Derivative);

/// <summary>Controls fitting and optional simplification of a boundary-constrained loft.</summary>
/// <param name="Axis">The increasing surface parameter from one section to the next.</param>
/// <param name="Degree">The requested fit degree, or the highest rail degree with rails and cubic without them.</param>
/// <param name="IntersectionTolerance">The nonnegative model-space tolerance for section corners on rails.</param>
/// <param name="KnotRemovalTolerance">A model-space simplification tolerance. Zero retains the interpolation knots.</param>
public sealed record SurfaceBoundaryLoftOptions(SurfaceParameterAxis Axis = SurfaceParameterAxis.U, int? Degree = null,
    double IntersectionTolerance = 1e-7, double KnotRemovalTolerance = 0);

public sealed partial class BSplineSurface
{
    /// <summary>Fits a surface through sections with optional exact rails and cross-boundary continuity.</summary>
    /// <param name="sections">Two or more ordered sections oriented consistently across the loft.</param>
    /// <param name="sectionParameters">One increasing site per section. With no rails, empty uses averaged chord lengths.</param>
    /// <param name="minimumRail">An optional rail through the first endpoint of each section.</param>
    /// <param name="maximumRail">An optional rail through the last endpoint of each section.</param>
    /// <param name="start">The optional first partial at the start section, in increasing loft parameter units.</param>
    /// <param name="end">The optional first partial at the end section, in increasing loft parameter units.</param>
    /// <param name="loftKnots">Optional expanded clamped knots before rail alignment. Each constrained end adds one control and knot.</param>
    /// <param name="options">The loft direction, degree, and fitting tolerances.</param>
    /// <returns>The surface with the supplied rails as boundary isocurves and the prescribed end conditions.</returns>
    /// <remarks>
    /// The end fields use the same active intervals as their input sections. At guided corners the rail
    /// supplies the position and first partial. A C1 field must agree with that Cartesian partial.
    /// A G1 field must point along the rail tangent and can receive a scalar or affine speed factor.
    /// Position agreement uses the intersection tolerance. Derivative agreement uses that tolerance
    /// relative to the larger of one and the two Cartesian speeds.
    /// </remarks>
    /// <exception cref="ArgumentException">A section, rail, parameter, knot sequence, or boundary field is inconsistent.</exception>
    /// <exception cref="ArithmeticException">The surface interpolation is singular or cannot be represented.</exception>
    public static BSplineSurface CreateLoftWithBoundaryContinuity(ReadOnlySpan<BSplineCurve> sections,
        ReadOnlySpan<double> sectionParameters = default, BSplineCurve? minimumRail = null, BSplineCurve? maximumRail = null,
        SurfaceLoftBoundaryConstraint? start = null, SurfaceLoftBoundaryConstraint? end = null,
        ReadOnlySpan<double> loftKnots = default, SurfaceBoundaryLoftOptions? options = null)
    {
        options ??= new();
        var hasRails = minimumRail is not null || maximumRail is not null;
        if (sections.Length < 2)
            throw new ArgumentException("A loft requires at least two sections.", nameof(sections));
        if ((hasRails || !sectionParameters.IsEmpty) && sectionParameters.Length != sections.Length)
            throw new ArgumentException("Provide one site per section when specifying sites or rails.", nameof(sectionParameters));
        if (options.Axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V) || options.Degree is < 1 ||
            !(options.IntersectionTolerance >= 0 && double.IsFinite(options.IntersectionTolerance)) ||
            !(options.KnotRemovalTolerance >= 0 && double.IsFinite(options.KnotRemovalTolerance)))
            throw new ArgumentOutOfRangeException(nameof(options));
        if (!sectionParameters.IsEmpty)
            ValidateGridParameters(sectionParameters, nameof(sectionParameters));
        minimumRail = PrepareLoftRail(minimumRail, sectionParameters, nameof(minimumRail));
        maximumRail = PrepareLoftRail(maximumRail, sectionParameters, nameof(maximumRail));
        var (prepared, scales) = PrepareGuidedLoftSections(sections, sectionParameters,
            minimumRail, maximumRail, options.IntersectionTolerance);

        var count = sections.Length + (start is null ? 0 : 1) + (end is null ? 0 : 1);
        var railDegree = Math.Max(minimumRail?.Degree ?? 0, maximumRail?.Degree ?? 0);
        var fitDegree = Math.Min(options.Degree ?? (hasRails ? railDegree : 3), count - 1);
        if (fitDegree < 2 && (start is not null || end is not null))
        {
            if (options.Degree == 1)
                throw new ArgumentException("A loft with cross-boundary derivatives requires at least quadratic degree.", nameof(options));
            fitDegree = 2;
        }
        var startField = PrepareLoftBoundary(start, sections[0], prepared, scales[0], minimumRail, maximumRail,
            atStart: true, options.IntersectionTolerance);
        var endField = PrepareLoftBoundary(end, sections[^1], prepared, scales[^1], minimumRail, maximumRail,
            atStart: false, options.IntersectionTolerance);
        var (startControls, endControls) = AlignLoftBoundaryFields(prepared, startField, endField);
        var parameters = sectionParameters.IsEmpty ? GetLoftSites(prepared) : sectionParameters;
        var knots = GetLoftKnots(parameters, loftKnots, fitDegree, count, start is not null, end is not null);
        var surface = FitLoftRailColumns(prepared, parameters, knots, fitDegree, Math.Max(fitDegree, railDegree),
            minimumRail, maximumRail, startControls, endControls);

        if (options.KnotRemovalTolerance > 0)
        {
            var protect = new List<double>();
            if (minimumRail is not null)
                protect.AddRange(minimumRail.Knots);
            if (maximumRail is not null)
                protect.AddRange(maximumRail.Knots);
            if (start is not null)
                protect.Add(surface.KnotsU[surface.DegreeU + 1]);
            if (end is not null)
                protect.Add(surface.KnotsU[surface.ControlPointCountU - 1]);
            surface = surface.RemoveKnots(options.KnotRemovalTolerance, removeV: false,
                protectedKnotsU: CollectionsMarshal.AsSpan(protect)).Surface;
        }
        return options.Axis == SurfaceParameterAxis.U ? surface : surface.SwapUV();
    }

    private sealed record LoftBoundaryField(HomogeneousBSplineCurve Derivative, HomogeneousBSplineCurve? WeightCorrection);
    private readonly record struct LoftRailDerivative(Vector3d Cartesian, double WeightRate, double HomogeneousSpeed);

    private static LoftBoundaryField? PrepareLoftBoundary(SurfaceLoftBoundaryConstraint? constraint,
        BSplineCurve input, BSplineCurve[] sections, (double Start, double End) scale,
        BSplineCurve? minimumRail, BSplineCurve? maximumRail, bool atStart, double tolerance)
    {
        if (constraint is null)
            return null;
        var field = constraint.Field ?? throw new ArgumentException("A boundary constraint requires a derivative field.");
        if (constraint.Kind is not (SplineEndpointConstraintKind.Derivative or SplineEndpointConstraintKind.TangentDirection))
            throw new ArgumentOutOfRangeException(nameof(constraint));
        if (field.DomainStart != input.DomainStart || field.DomainEnd != input.DomainEnd)
            throw new ArgumentException("The derivative field must use the corresponding end section interval.", nameof(constraint));

        var section = sections[atStart ? 0 : ^1];
        field = field.Extract(new(field.DomainStart, field.DomainEnd));
        if (field.Degree == 0)
            field = field.ElevateDegree(1);
        SplineBasis.ValidateKnots(field.Knots, field.Degree, field.ControlPoints.Length, nameof(constraint));
        if (field.DomainStart != section.DomainStart || field.DomainEnd != section.DomainEnd)
        {
            var knotBasis = new BSplineCurve(field.Degree, new Point3d[field.ControlPoints.Length], field.Knots);
            var mapped = knotBasis.Reparameterize(new(section.DomainStart, section.DomainEnd));
            field = new(field.Degree, field.ControlPoints, mapped.Knots);
        }
        field = field.MultiplyByAffine(scale.Start, scale.End);

        var firstWeight = LoftControlWeight(section, 0);
        var lastWeight = LoftControlWeight(section, section.ControlPoints.Length - 1);
        var firstField = field.ControlPoints[0];
        var lastField = field.ControlPoints[^1];
        var firstDirection = LoftCartesianDerivative(section.ControlPoints[0], firstWeight, firstField);
        var lastDirection = LoftCartesianDerivative(section.ControlPoints[^1], lastWeight, lastField);
        var firstRail = GetLoftRailDerivative(minimumRail, atStart);
        var lastRail = GetLoftRailDerivative(maximumRail, atStart);
        var (firstGain, lastGain) = constraint.Kind == SplineEndpointConstraintKind.TangentDirection
            ? LoftTangentGains(sections, firstRail, lastRail, firstField, lastField, firstDirection, lastDirection)
            : (1d, 1d);
        var firstCorrection = LoftWeightCorrection(firstRail, firstDirection.Scale(firstGain), firstField.Weight * firstGain,
            firstWeight, tolerance);
        var lastCorrection = LoftWeightCorrection(lastRail, lastDirection.Scale(lastGain), lastField.Weight * lastGain,
            lastWeight, tolerance);
        if (firstRail is null)
            firstCorrection = lastCorrection;
        if (lastRail is null)
            lastCorrection = firstCorrection;

        var derivative = field.MultiplyByAffine(firstGain, lastGain);
        if (firstCorrection == 0 && lastCorrection == 0)
            return new(derivative, null);

        var sectionControls = new HomogeneousPoint3d[section.ControlPoints.Length];
        for (var i = 0; i < sectionControls.Length; i++)
        {
            var (numerator, weight) = ReadLoftControl(section, i);
            sectionControls[i] = new(numerator, weight);
        }
        var correction = new HomogeneousBSplineCurve(section.Degree, sectionControls, section.Knots)
            .MultiplyByAffine(firstCorrection, lastCorrection);
        return new(derivative, correction);
    }

    private static Vector3d LoftCartesianDerivative(Point3d point, double weight, HomogeneousPoint3d field) =>
        field.Numerator.Subtract(point.OffsetFrom(default).Scale(field.Weight)).Divide(weight);

    private static LoftRailDerivative? GetLoftRailDerivative(BSplineCurve? rail, bool atStart)
    {
        if (rail is null)
            return null;
        var site = atStart ? rail.DomainStart : rail.DomainEnd;
        var (point, derivative) = rail.EvaluateWithDerivative(site);
        if (rail.Weights.IsEmpty)
            return new(derivative, 0, derivative.Length);
        var rate = atStart
            ? (rail.Weights[1] - rail.Weights[0]) / (rail.Knots[rail.Degree + 1] - site)
            : (rail.Weights[^1] - rail.Weights[^2]) / (site - rail.Knots[rail.ControlPoints.Length - 1]);
        rate *= rail.Degree;
        var rho = atStart ? rail.Weights[0] : rail.Weights[^1];
        var numerator = derivative.Scale(rho).Add(point.OffsetFrom(default).Scale(rate));
        return new(derivative, rate, double.Hypot(numerator.Length, rate));
    }

    private static (double Start, double End) LoftTangentGains(BSplineCurve[] sections, LoftRailDerivative? minimumRail,
        LoftRailDerivative? maximumRail, HomogeneousPoint3d start, HomogeneousPoint3d end,
        Vector3d startDirection, Vector3d endDirection)
    {
        var length0 = 0d;
        var length1 = 0d;
        for (var i = 1; i < sections.Length; i++)
        {
            length0 += sections[i].ControlPoints[0].OffsetFrom(sections[i - 1].ControlPoints[0]).Length;
            length1 += sections[i].ControlPoints[^1].OffsetFrom(sections[i - 1].ControlPoints[^1]).Length;
        }
        var speed0 = minimumRail?.HomogeneousSpeed ?? length0;
        var speed1 = maximumRail?.HomogeneousSpeed ?? length1;
        if (minimumRail is not null && maximumRail is null)
            speed1 *= speed0 / length0;
        if (maximumRail is not null && minimumRail is null)
            speed0 *= speed1 / length1;
        var gain0 = minimumRail is { } min ? min.Cartesian.Length / startDirection.Length :
            speed0 / double.Hypot(start.Numerator.Length, start.Weight);
        var gain1 = maximumRail is { } max ? max.Cartesian.Length / endDirection.Length :
            speed1 / double.Hypot(end.Numerator.Length, end.Weight);
        if (!(gain0 > 0 && double.IsFinite(gain0) && gain1 > 0 && double.IsFinite(gain1)))
            throw new ArgumentException("A G1 condition requires nonzero, finite boundary directions and target speeds.");

        if (minimumRail is null && maximumRail is null)
        {
            if (SweepLengthsAgree(gain0, 1, .92) && SweepLengthsAgree(gain1, 1, .92))
                return (1, 1);
            if (SweepLengthsAgree(speed0, speed1, .88))
                return (.5 * gain0 + .5 * gain1, .5 * gain0 + .5 * gain1);
        }
        if (minimumRail is not null && maximumRail is null && SweepLengthsAgree(gain1, 1, .92))
            return (gain0, gain0);
        if (maximumRail is not null && minimumRail is null && SweepLengthsAgree(gain0, 1, .92))
            return (gain1, gain1);
        return (gain0, gain1);
    }

    private static double LoftWeightCorrection(LoftRailDerivative? rail, Vector3d direction,
        double weightRate, double weight, double tolerance)
    {
        if (rail is not { } required)
            return 0;
        var gap = required.Cartesian.Subtract(direction).Length;
        if (!(direction.IsFinite && gap <= tolerance * Math.Max(1, Math.Max(required.Cartesian.Length, direction.Length))))
            throw new ArgumentException("The cross-boundary derivative does not match the rail tangent at the corner.");
        var difference = required.WeightRate - weightRate;
        if (Math.Abs(difference) <= Math.ScaleB(Math.Max(Math.Abs(required.WeightRate), Math.Abs(weightRate)), -47))
            return 0;
        var correction = difference / weight;
        if (!double.IsFinite(correction))
            throw new ArithmeticException("The corner weight derivative cannot be reconciled in finite precision.");
        return correction;
    }

    private static (HomogeneousPoint3d[] Start, HomogeneousPoint3d[] End) AlignLoftBoundaryFields(
        BSplineCurve[] sections, LoftBoundaryField? start, LoftBoundaryField? end)
    {
        if (start is null && end is null)
            return ([], []);
        HomogeneousBSplineCurve?[] fields = [start?.Derivative, start?.WeightCorrection, end?.Derivative, end?.WeightCorrection];
        var degree = sections[0].Degree;
        foreach (var field in fields)
            degree = Math.Max(degree, field?.Degree ?? 0);
        var bases = new List<BSplineCurve>();
        for (var i = 0; i < sections.Length; i++)
        {
            sections[i] = sections[i].ElevateDegree(degree);
            bases.Add(sections[i]);
        }
        for (var i = 0; i < fields.Length; i++)
        {
            if (fields[i] is not { } field)
                continue;
            field = field.ElevateDegree(degree);
            fields[i] = field;
            bases.Add(new(degree, new Point3d[field.ControlPoints.Length], field.Knots));
        }
        var (commonKnots, edits) = BSplineCurve.PlanKnotAlignment(bases.ToArray(), degree, tolerance: 0);
        for (var i = 0; i < sections.Length; i++)
            sections[i] = sections[i].ApplyKnotAlignment(edits[i], commonKnots, rational: false, nameof(sections));
        var nextEdit = sections.Length;
        for (var i = 0; i < fields.Length; i++)
            if (fields[i] is { } field)
                fields[i] = field.InsertKnots(CollectionsMarshal.AsSpan(edits[nextEdit++].Insertions));

        return (CombineLoftFields(fields[0], fields[1]), CombineLoftFields(fields[2], fields[3]));
    }

    private static HomogeneousPoint3d[] CombineLoftFields(HomogeneousBSplineCurve? derivative, HomogeneousBSplineCurve? correction)
    {
        if (derivative is null)
            return [];
        var controls = derivative.ControlPoints.ToArray();
        if (correction is not null)
            for (var i = 0; i < controls.Length; i++)
            {
                var a = controls[i];
                var b = correction.ControlPoints[i];
                var numerator = a.Numerator.Add(b.Numerator);
                var weight = a.Weight + b.Weight;
                if (!(numerator.IsFinite && double.IsFinite(weight)))
                    throw new ArithmeticException("The adjusted cross-boundary derivative exceeds the finite range.");
                controls[i] = new(numerator, weight);
            }
        return controls;
    }
}
