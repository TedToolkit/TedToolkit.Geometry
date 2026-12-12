// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Maps full-interval results of solidcore/src/topology/edgeuse/p3.rs::create_uv_trim_curve_fitted.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry.Convert;

public static partial class BrepConverter
{
    // SmlibImportTrims reads a clamped net through core/convert.rs::bspline_surface_from_arrays.
    // Even its polynomial record has weighted CPoints in that temporary sheet.
    private static BSplineSurface? ReadNativeStepTrimProvider(BSplineSurface support)
    {
        if (!Clamped(support.KnotsU, support.DegreeU) || !Clamped(support.KnotsV, support.DegreeV))
            return null;
        if (!support.Weights.IsEmpty)
            return support;

        var weights = new double[support.ControlPoints.Length];
        Array.Fill(weights, 1d);
        return new(support.DegreeU, support.DegreeV, support.ControlPoints, support.KnotsU, support.KnotsV, weights);

        static bool Clamped(ReadOnlySpan<double> knots, int degree) =>
            knots[degree] == knots[0] && knots[^(degree + 1)] == knots[^1];
    }

    private static bool TryDropNativeStepRawBoundary(BSplineSurface provider, SurfaceBoundaryEdge boundary,
        double edgeTolerance, double sourceTolerance, [NotNullWhen(true)] out BSplineCurve2d? curve, out double gap)
    {
        curve = null;
        gap = 0;
        if (edgeTolerance > sourceTolerance)
            return false;

        // The STEP reader already retained the modeled rational EDGE_CURVE form and its clock.
        var spline = boundary.Curve as BSplineCurve;
        if (spline is null && boundary.Curve is HomogeneousBSplineCurve homogeneous)
        {
            foreach (var control in homogeneous.ControlPoints)
                if (!(control.Weight > 0))
                    return false;
            if (!homogeneous.TryToBSplineCurve(out spline))
                return false;
        }
        if (spline is null)
            return false;

        try
        {
            // cover_gaps reads the temporary sheet's own face zone and the kernel's
            // normal-size context intersection tolerance. The raw zone is not the
            // later cover recorded by STEP's 17-station raise_edges.
            const double contextIntersectionTolerance = 2 * Brep.DefaultTolerance;
            if (!provider.TryMeasureNativeStepBareEdgeGap(spline, boundary.Interval, contextIntersectionTolerance,
                    .5 * sourceTolerance, providerHasRationalNet: true, out var sampled))
                return false;
            var coverage = Math.Max(sourceTolerance, 3 * sampled);
            if (!(coverage > 0 && coverage <= 1))
                return false;

            if (!provider.TryDropRegularStepBoundary(spline, boundary.Interval, .5 * coverage,
                    providerHasRationalNet: true, out var projected))
                return provider.TryRecoverNativeStepPointDrop(spline, boundary.Interval, coverage, providerHasRationalNet: true,
                    out curve);

            var pcurve = projected.Trace.ParameterCurve;
            var uv = new Point2d[pcurve.ControlPoints.Length];
            for (var i = 0; i < uv.Length; i++)
                uv[i] = new(pcurve.ControlPoints[i].X, pcurve.ControlPoints[i].Y);
            curve = new(pcurve.Degree, uv, pcurve.Knots);
            gap = projected.MaximumSampledDistance;
            return true;
        }
        catch (ArithmeticException)
        {
            // An unresolved native-path input remains eligible for the importer's existing route.
            return false;
        }
    }
}
