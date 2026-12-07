// SPDX-FileCopyrightText: Copyright (c) 2026 NVIDIA CORPORATION & AFFILIATES. All rights reserved.
// SPDX-License-Identifier: Apache-2.0
// Adapts SmCrvOnSurf::ApproximateCurve and GetOrCreateBSApproxPointer in USD BRep v1.0.2.

namespace TedToolkit.Geometry;

public sealed partial class CurveOnSurface
{
    private SpatialApproximation? _approximation;

    internal bool TryGetSpatialApproximation(double tolerance, CurveApproximationOptions options,
        SortedSet<double> cuts, out CurveApproximationResult result)
    {
        var entry = Volatile.Read(ref _approximation);
        result = default;
        if (entry is null || entry.Tolerance != tolerance || entry.Options != options || !entry.Cuts.SequenceEqual(cuts))
            return false;
        result = entry.Result;
        return true;
    }

    internal void SaveSpatialApproximation(double tolerance, CurveApproximationOptions options, SortedSet<double> cuts,
        CurveApproximationResult result) =>
        Volatile.Write(ref _approximation, new(tolerance, options, cuts.ToArray(), result));

    internal (Point3d Point, Vector3d Derivative) EvaluateFitBoundary(double parameter, SplineKnotSide side)
    {
        if (!TryGetBreakSite(parameter, out var site))
            return EvaluateWithDerivative(parameter, side);
        var sample = EvaluateFirstAtLimit(parameter, side, side == SplineKnotSide.Left ? site.Left : site.Right);
        if (ParameterCurve.HasPointQueryBreak(parameter))
            return sample;

        // Both spatial limits share a position. Use one evaluation so roundoff cannot introduce a join gap.
        var uv = EvaluateUv(parameter);
        var u = site.Right.U.Knot ?? uv.X;
        var v = site.Right.V.Knot ?? uv.Y;
        return (Surface.Evaluate(Math.Clamp(u, SurfaceDomain.Min.X, SurfaceDomain.Max.X),
            Math.Clamp(v, SurfaceDomain.Min.Y, SurfaceDomain.Max.Y)), sample.Derivative);
    }

    internal bool InterpolatesCuts(BSplineCurve candidate, SortedSet<double> cuts)
    {
        const double relativeRoundoff = 32 * 2.2204460492503131e-16;
        foreach (var parameter in cuts)
        {
            var side = parameter == candidate.DomainEnd ? SplineKnotSide.Left : SplineKnotSide.Right;
            var point = EvaluateFitBoundary(parameter, side).Point;
            if (candidate.Evaluate(parameter, side).OffsetFrom(point).Length > relativeRoundoff * (1 + point.MaximumMagnitude))
                return false;
        }
        return true;
    }

    private sealed record SpatialApproximation(double Tolerance, CurveApproximationOptions Options, double[] Cuts,
        CurveApproximationResult Result);
}
