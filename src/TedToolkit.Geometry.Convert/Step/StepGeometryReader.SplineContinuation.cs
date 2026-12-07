// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the short end-span continuation in solidcore-step/src/assembly/extend.rs.

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private const double MaximumStepSplineExtensionFraction = .05;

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
            if (form.IsClosed(axis, distanceTolerance: tolerance))
                return null;

            var knots = alongU ? form.KnotsU : form.KnotsV;
            var degree = alongU ? form.DegreeU : form.DegreeV;
            var first = degree + 1;
            var last = knots.Length - degree - 2;
            while (first < knots.Length && knots[first] <= domain.Start)
                first++;
            while (last >= 0 && knots[last] >= domain.End)
                last--;
            if (first == knots.Length || last < 0 ||
                extendStart && domain.Start - interval.Min > (knots[first] - domain.Start) * MaximumStepSplineExtensionFraction ||
                extendEnd && interval.Max - domain.End > (domain.End - knots[last]) * MaximumStepSplineExtensionFraction)
                return null;
            // The STEP continuation ends at the authored trims, so snapping cannot enlarge the allowed span.
            if (extendStart)
                form = form.ContinueEndpointSpanTo(interval.Min, axis);
            if (extendEnd)
                form = form.ContinueEndpointSpanTo(interval.Max, axis);
            var covered = alongU ? form.DomainU : form.DomainV;
            return covered.Start <= interval.Min && covered.End >= interval.Max ? form : null;
        }
    }
}
