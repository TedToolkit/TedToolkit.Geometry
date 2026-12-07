// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts skin_with_end_tangents in sweep/skin_ends.rs.

namespace TedToolkit.Geometry;

/// <summary>Sets the direction and relative speed of a loft's first partial along an end section.</summary>
/// <param name="Direction">The finite nonzero direction in increasing loft parameter order.</param>
/// <param name="Weight">The positive finite multiplier on the speed of each straight control row to its neighbor.</param>
public readonly record struct LoftEndTangent(Vector3d Direction, double Weight = 1);

public sealed partial class BSplineSurface
{
    /// <summary>Interpolates sections with specified tangent directions and chord-scaled speeds at their ends.</summary>
    /// <param name="sections">At least two ordered, consistently oriented splines.</param>
    /// <param name="start">The tangent condition at the first section. Null leaves that end free.</param>
    /// <param name="end">The tangent condition at the final section, pointing in increasing loft parameter order.</param>
    /// <param name="sectionParameters">One increasing site per section, or empty for averaged chord-length spacing.</param>
    /// <param name="axis">The parameter that advances through the sections.</param>
    /// <param name="degree">The requested fit degree, reduced to the number of constraints minus one.</param>
    /// <param name="knotRemovalTolerance">The model-space simplification tolerance. Zero retains the solved interpolation.</param>
    /// <returns>The skin and the sites used to calculate the end derivatives.</returns>
    /// <remarks>Each compatible end control has its own speed. For rational sections the derivative of the
    /// weight is zero at a constrained end, so the Cartesian tangent stays in the specified direction across the section.</remarks>
    /// <exception cref="ArgumentException">An end condition, section or parameter sequence is invalid.</exception>
    /// <exception cref="ArithmeticException">The derivative or the fitted surface exceeds double precision.</exception>
    public static (BSplineSurface Surface, double[] SectionParameters) CreateLoftWithEndTangents(ReadOnlySpan<BSplineCurve> sections,
        LoftEndTangent? start = null, LoftEndTangent? end = null, ReadOnlySpan<double> sectionParameters = default,
        SurfaceParameterAxis axis = SurfaceParameterAxis.U, int degree = 3, double knotRemovalTolerance = 0)
    {
        if (sections.Length < 2 || start is null && end is null)
            throw new ArgumentException("An end-tangent loft needs at least two sections and one end condition.", nameof(sections));
        if (axis is not (SurfaceParameterAxis.U or SurfaceParameterAxis.V) || degree < 1 ||
            !(knotRemovalTolerance >= 0 && double.IsFinite(knotRemovalTolerance)))
            throw new ArgumentOutOfRangeException(nameof(degree), "Use a valid loft axis, degree and simplification tolerance.");
        var prepared = BSplineCurve.MakeCompatible(sections, knotTolerance: 0);
        var sites = sectionParameters.IsEmpty ? GetLoftSites(prepared) : sectionParameters.ToArray();
        if (sites.Length != prepared.Length)
            throw new ArgumentException("Supply one parameter per section.", nameof(sectionParameters));
        ValidateGridParameters(sites, nameof(sectionParameters));
        var constrained = prepared.Length + (start.HasValue ? 1 : 0) + (end.HasValue ? 1 : 0);
        var fitDegree = Math.Min(degree, constrained - 1);
        var startField = ReadEndTangentField(start, prepared[0], prepared[1], sites[1] - sites[0], arriving: false);
        var endField = ReadEndTangentField(end, prepared[^1], prepared[^2], sites[^1] - sites[^2], arriving: true);
        var knots = GetLoftKnots(sites, [], fitDegree, constrained, start.HasValue, end.HasValue);
        var surface = FitLoftRailColumns(prepared, sites, knots, fitDegree, fitDegree, null, null, startField, endField);
        if (knotRemovalTolerance > 0)
        {
            var protect = new List<double>(2);
            if (start.HasValue)
                protect.Add(knots[fitDegree + 1]);
            if (end.HasValue)
                protect.Add(knots[constrained - 1]);
            surface = surface.RemoveKnots(knotRemovalTolerance, removeV: false, protectedKnotsU: protect.ToArray()).Surface;
        }
        return (axis == SurfaceParameterAxis.U ? surface : surface.SwapUV(), sites);
    }

    private static HomogeneousPoint3d[] ReadEndTangentField(LoftEndTangent? tangent, BSplineCurve section,
        BSplineCurve beside, double step, bool arriving)
    {
        if (tangent is not { } condition)
            return [];
        if (!(condition.Weight > 0 && double.IsFinite(condition.Weight)) ||
            !condition.Direction.TryUnitize(out var direction) || !(step > 0 && double.IsFinite(step)))
            throw new ArgumentException("An end tangent needs a finite nonzero direction, positive weight and positive parameter step.");
        var controls = new HomogeneousPoint3d[section.ControlPoints.Length];
        for (var i = 0; i < controls.Length; i++)
        {
            var p = section.ControlPoints[i];
            var speed = beside.ControlPoints[i].OffsetFrom(p).Length / step;
            var derivative = direction.Scale(condition.Weight * speed);
            var numerator = derivative.Scale(section.Weights.IsEmpty ? 1 : section.Weights[i]);
            if (!derivative.IsFinite || !p.Along(derivative, arriving ? 1 : -1).IsFinite || !numerator.IsFinite)
                throw new ArithmeticException("The end derivative strip exceeds the finite coordinate range.");
            controls[i] = new(numerator, 0);
        }
        return controls;
    }
}
