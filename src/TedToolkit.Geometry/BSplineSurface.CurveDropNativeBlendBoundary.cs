// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the nonsingular branch of surface_drop_lib/p3.rs::drop_curve_base_in
// for the rebuilt analytic carrier and owner trims of a regular blend.

namespace TedToolkit.Geometry;

public sealed partial class BSplineSurface
{
    internal bool TryRedropNativeBlendBoundary(BSplineCurve source, ParameterInterval interval,
        double zone, CancellationToken cancellationToken, out SurfaceCurveDrop drop)
    {
        var driver = new CurveDropTrace(this, source, zone, ActiveSurfaceBounds, trim: false, cancellationToken);
        return driver.TryRedropNativeBlendBoundary(source, interval, out drop);
    }

    private sealed partial class CurveDropTrace
    {
        internal bool TryRedropNativeBlendBoundary(BSplineCurve source, ParameterInterval interval,
            out SurfaceCurveDrop drop)
        {
            drop = default;
            if (surface.DegreeU > 17 || surface.DegreeV > 17 || IsClosed(alongU: false) ||
                surface.FindSingularities() != SurfaceBoundarySides.None)
                return false;

            // knot_lines.rs::KnotLines::of uses the native carrier kind. The
            // underlying rational net of a revolution or cone has no knot events.
            _dropKnotLines = [];
            _useNativeStepOffsetEvaluation = true;
            var sourceStart = source.EvaluateJet(interval.Min, SplineKnotSide.Right);
            var pointZone = Math.Max(tolerance / 100, SurfaceEffectiveZero);
            if (!surface.TryReadNativeStepMinimizeFeet(sourceStart.Position, bounds, pointZone,
                    providerHasRationalNet: true, out var starts) || starts.Length != 1 ||
                ReadNativeSeamPoint(interval.Min, starts[0], sourceStart, reverseTangent: false).GoodDrop != true)
                return false;

            var closedU = IsClosed(alongU: true);
            var uvTolerance = ReadRegularStepUvTolerance();
            if (closedU)
                starts = ReadRegularStepSeeds(starts[0], sourceStart.FirstDerivative, uvTolerance.X);
            var result = DropRegularStepTrace(source, interval, starts, uvTolerance, followKnotLines: false, closedU: closedU);
            if (result.Curves is not [var complete] || complete.Trace.DomainStart != interval.Min ||
                complete.Trace.DomainEnd != interval.Max)
                return false;
            drop = new(complete.Trace, result.MaximumDistance, result.MaximumDeviation);
            return true;
        }
    }
}
