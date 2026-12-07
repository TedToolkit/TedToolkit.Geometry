// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the analytic support route and certified net usage of SolidCore's surface intersection.

namespace TedToolkit.Geometry;

internal sealed partial class ProtoTopologyManager
{
    private static SplineTraceIntersection? TryTraceBlendAgainstAnalyticSupport(FacePairOperand first, FacePairOperand second,
        double tolerance, CancellationToken cancellationToken)
    {
        var firstBlend = first.Face.ProceduralBlend;
        var secondBlend = second.Face.ProceduralBlend;
        if ((firstBlend is null) == (secondBlend is null))
            return null;

        try
        {
            var blendIsFirst = firstBlend is not null;
            var blendBound = (firstBlend ?? secondBlend!).FormDeviationBound;
            var analytic = blendIsFirst ? second : first;
            var (support, allowance) = ReadCertifiedAnalyticSupport(analytic.Face, tolerance, cancellationToken);
            var available = ((RoundedInterval)tolerance).TightSubtract(blendBound).TightSubtract(allowance).Low;
            if (support is null || !(available > 0))
                return null;
            var a = SurfaceIntersections.PrepareSplineIntersectionPatchCore(first.Face.Surface, first.Domain,
                blendIsFirst ? null : support, null);
            var b = SurfaceIntersections.PrepareSplineIntersectionPatchCore(second.Face.Surface, second.Domain,
                blendIsFirst ? support : null, null);
            if (!SurfaceIntersections.TryIntersectSplineTraces(a, b, available, out var trace, cancellationToken) ||
                trace.Curves.IsEmpty)
                return null;

            // Every fitted curve must lift to both nets before allowance is added for the retained definitions.
            foreach (var curve in trace.Curves.Span)
                if (curve.IsCoincidentBoundary || !IsBounded(curve.Curve, curve.FirstParameters, first.Face.Surface) ||
                    !IsBounded(curve.Curve, curve.SecondParameters, second.Face.Surface))
                    return null;
            foreach (var site in trace.Points.Span)
                if (!FitsSite(site))
                    return null;
            foreach (var site in trace.Junctions.Span)
                if (!FitsSite(site))
                    return null;
            return trace;

            bool IsBounded(BSplineCurve curve, BSplineCurve parameters, BSplineSurface net) =>
                curve.TryBoundLiftGap(parameters, net, out var bound, resolution: available / 100,
                    sufficientBound: available, cancellationToken: cancellationToken) && bound <= available;

            bool FitsSite(SurfaceIntersectionSample site)
            {
                var p = first.Domain.Clamp(site.FirstParameters);
                var q = second.Domain.Clamp(site.SecondParameters);
                return first.Face.Surface.Evaluate(p.X, p.Y).OffsetFrom(site.Point).Length <= available &&
                    second.Face.Surface.Evaluate(q.X, q.Y).OffsetFrom(site.Point).Length <= available;
            }
        }
        catch (Exception error) when (error is ArgumentException or ArithmeticException or NotSupportedException)
        {
            return null;
        }
    }
}
