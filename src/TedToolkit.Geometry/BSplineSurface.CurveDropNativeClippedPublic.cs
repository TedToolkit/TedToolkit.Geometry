// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Dispatch for the regular singly closed spline subset of SolidCore
// intersect/surface_drop_lib/p1.rs::drop_and_trim_curve_in_context at d8b62e4fedef39826d12e5956c7ebcd4402c23e6.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    private enum ClippedOrdinaryStatus { Unsupported, Refused, Completed }

    private delegate ClippedOrdinaryStatus ReadClippedOrdinary(BSplineCurve source, ParameterInterval interval,
        Bounds2d chart, double tolerance, CancellationToken cancellationToken,
        out (SurfaceCurveDrop[] Curves, double Distance, double Deviation) result);

    /// <summary>Tries the source on-surface, all-starts clipping route on a supported regular spline chart.</summary>
    /// <remarks>
    /// The public curve and rectangle have passed normal argument validation. The driver publishes only
    /// after every qualifying start has run its ordinary or clipped continuation. Source refusals outside
    /// this subset leave the established public route in control.
    /// </remarks>
    private bool TryDropNativePublicClipped(ICurve3d curve, SurfaceCurveDropBranchSelection selection, double tolerance,
        ParameterInterval interval, Bounds2d chart, bool keepDistant, bool curveIsOnSurface,
        CancellationToken cancellationToken, out SurfaceCurveDrop[] result)
    {
        result = [];
        if (!curveIsOnSurface || keepDistant || selection != SurfaceCurveDropBranchSelection.AllClosest ||
            chart != ActiveSurfaceBounds || _weights.Length != 0 || DegreeU > 17 || DegreeV > 17 ||
            curve is not BSplineCurve spline || !spline.Weights.IsEmpty || spline.Degree > 17)
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        var driver = new CurveDropTrace(this, spline, tolerance, chart, trim: true, cancellationToken, curveIsOnSurface: true);
        try
        {
            return driver.TryDropNativePublicClipped(spline, interval, out result);
        }
        catch (ArithmeticException)
        {
            // The scoped replay could not establish the native outcome. Use the established query.
            return false;
        }
    }

    private sealed partial class CurveDropTrace
    {
        internal bool TryDropNativePublicClipped(BSplineCurve spline, ParameterInterval interval,
            out SurfaceCurveDrop[] result)
        {
            result = [];
            // This covers regular sites separated by one C0 U line. The provider's exact source
            // boundary and singularity branches remain with the established search otherwise.
            if (_dropKnotLines.Length != 1 || !_dropKnotLines[0].AlongU ||
                !IsClosed(alongU: true) || IsClosed(alongU: false) ||
                surface.FindSingularities() != SurfaceBoundarySides.None)
                return false;

            if (!TryDropNativeClippedSeamRuns(spline, interval, SurfaceNeighborhoodTolerance, hasOwner: false,
                    ReadOrdinary, out var completed))
                return false;
            // drop_and_trim_curve_in_context walks the trace output in insertion order and skips
            // pieces whose reported distance exceeds the caller tolerance. No sorting or deduplication.
            result = Array.FindAll(completed, part => part.MaximumSampledDistance <= tolerance);
            return true;

            ClippedOrdinaryStatus ReadOrdinary(BSplineCurve source, ParameterInterval piece, Bounds2d chart,
                double zone, CancellationToken token,
                out (SurfaceCurveDrop[] Curves, double Distance, double Deviation) ordinary) =>
                new CurveDropTrace(surface, source, zone, chart, trim: false, token)
                    .ReadNativeRestrictedOrdinary(source, piece, out ordinary);
        }
    }
}
