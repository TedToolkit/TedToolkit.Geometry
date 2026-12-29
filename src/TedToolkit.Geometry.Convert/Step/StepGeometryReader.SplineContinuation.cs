// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the short end-span continuation in solidcore-step/src/assembly/extend.rs.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const double MaximumStepSplineExtensionFraction = .1;

    private BSplineSurface? TryContinueSplineForAuthoredTrims(BSplineSurface surface, ulong surfaceId,
        IEnumerable<FaceBoundaryUse[]> boundaries, double tolerance)
    {
        try
        {
            var need = Bounds2d.Empty;
            var seen = new HashSet<ulong>();
            foreach (var loop in boundaries)
                foreach (var edge in loop)
                {
                    if (edge.SourceEdge is not { } id)
                        continue;
                    foreach (var trimId in ReadAuthoredSplineTrims(id, surfaceId))
                    {
                        if (!seen.Add(trimId))
                            continue;
                        var trim = ReadParameterCurve(trimId);
                        if (!(trim.DomainEnd > trim.DomainStart && double.IsFinite(trim.DomainEnd - trim.DomainStart)))
                            return null;
                        var spline = trim.GetSpline(new(trim.DomainStart, trim.DomainEnd));
                        foreach (var point in spline.ControlPoints)
                            need = need.Include(new(point.X, point.Y));
                    }
                }

            return need.IsInitial ? null : ContinueStepSplineToTrimBounds(surface, need, tolerance);
        }
        catch (Exception error) when (error is StepGeometryException or NotSupportedException or ArithmeticException or ArgumentException)
        {
            return null;
        }
    }

    internal static BSplineSurface? ContinueStepSplineToTrimBounds(BSplineSurface surface, Bounds2d need, double tolerance)
    {
        if (!need.Min.IsFinite || !need.Max.IsFinite || !need.IsValid)
            return null;

        try
        {
            var alongU = Continue(surface, SurfaceParameterAxis.U, need.U);
            if (alongU is null || Continue(alongU, SurfaceParameterAxis.V, need.V) is not { } result)
                return null;
            return ReferenceEquals(surface, result) ? null : result;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException)
        {
            return null;
        }

        BSplineSurface? Continue(BSplineSurface form, SurfaceParameterAxis axis, ParameterInterval interval)
        {
            var alongU = axis == SurfaceParameterAxis.U;
            var domain = alongU ? form.DomainU : form.DomainV;
            var extendStart = interval.Min < domain.Start;
            var extendEnd = interval.Max > domain.End;
            if (!extendStart && !extendEnd)
                return form;
            if (StepSplineCloses(form, axis, tolerance))
                return null;

            var knots = alongU ? form.KnotsU : form.KnotsV;
            var degree = alongU ? form.DegreeU : form.DegreeV;
            var first = degree + 1;
            var last = knots.Length - degree - 2;
            // Both limits refer to the original spans, even on a single Bézier patch.
            // Only the end being continued must be clamped.
            if (extendStart && (knots[0] != domain.Start ||
                    domain.Start - interval.Min > (knots[first] - domain.Start) * MaximumStepSplineExtensionFraction) ||
                extendEnd && (knots[^1] != domain.End ||
                    interval.Max - domain.End > (domain.End - knots[last]) * MaximumStepSplineExtensionFraction))
                return null;
            // The STEP continuation ends at the authored trims, so snapping cannot enlarge the allowed span.
            if (extendEnd)
                form = form.ContinueEndpointSpanTo(interval.Max, axis);
            if (extendStart)
                form = form.ContinueEndpointSpanTo(interval.Min, axis);
            var covered = alongU ? form.DomainU : form.DomainV;
            return covered.Start <= interval.Min && covered.End >= interval.Max ? form : null;
        }
    }

    // assembly/extend.rs::closes. A seam needs the same convex combination
    // on both sides. Coincident Cartesian poles alone cannot establish that.
    private static bool StepSplineCloses(BSplineSurface surface, SurfaceParameterAxis axis, double tolerance)
    {
        var alongU = axis == SurfaceParameterAxis.U;
        var stride = alongU ? 1 : surface.ControlPointCountV;
        var count = alongU ? surface.ControlPointCountV : surface.ControlPointCountU;
        var last = alongU ? (surface.ControlPointCountU - 1) * surface.ControlPointCountV : surface.ControlPointCountV - 1;
        var points = surface.ControlPoints;
        var weights = surface.Weights;
        var ratio = weights.IsEmpty ? 1 : weights[last] / weights[0];
        for (var i = 0; i < count; i++)
        {
            var first = i * stride;
            if (!(points[first].OffsetFrom(points[last + first]).Length <= tolerance))
                return false;
            if (weights.IsEmpty)
                continue;
            var scale = weights[last + first] / weights[first];
            if (!(Math.Abs(scale - ratio) <= 1e-12 * Math.Max(Math.Abs(scale), Math.Abs(ratio))))
                return false;
        }
        return true;
    }
}
