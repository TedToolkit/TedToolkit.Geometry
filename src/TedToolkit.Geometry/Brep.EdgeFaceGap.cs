// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p1.rs::calc_max_edge_face_gap and heal/gap.rs::EdgeFaceGap.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Estimates the largest separation of a spatial edge occurrence from its face support.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural loop order.</param>
    /// <param name="gap">The maximum sampled gap and its edge and surface witnesses on success.</param>
    /// <param name="cancellationToken">Cancels the scan between sites.</param>
    /// <returns>True when a gap can be measured over the edge interval.</returns>
    /// <remarks>The scan requests twenty sites and uses knot-span sampling for spline edges. It projects to the original
    /// support rectangle and produces the same result for either face side. For a procedural blend, the lifted
    /// UV trim can provide a nearby witness on the definition before a closest-point refinement is needed.</remarks>
    /// <exception cref="ArgumentException">The occurrence has no spatial edge.</exception>
    /// <exception cref="ArgumentOutOfRangeException">A face ID or occurrence index is invalid.</exception>
    /// <exception cref="ArithmeticException">A required evaluation exceeds double precision.</exception>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryGetMaximumEdgeFaceGap(BrepEdgeUseReference edgeUse, out SurfaceGapSample<double> gap,
        CancellationToken cancellationToken = default)
    {
        var (face, trim, edge) = RequireFaceEdgeUse(edgeUse, new(edgeUse.Face, false), 0);
        cancellationToken.ThrowIfCancellationRequested();
        gap = default;
        if (!(edge.Interval.Length > 0))
            return false;
        if (face.ProceduralBlend is { } blend)
            return TryMeasureBlendEdgeGap(edge, trim.ParameterCurve, blend, out gap, cancellationToken);
        try
        {
            if (!edge.Curve.TrySampleSurfaceGaps((ISurface3d?)face.Plane ?? face.NurbsForm, out var result, edge.Interval,
                face.NurbsForm.ActiveSurfaceBounds, cancellationToken: cancellationToken))
                return false;
            gap = result.Maximum;
            return true;
        }
        catch (ArithmeticException)
        {
            if (trim.ParameterCurve is null || !TryMeasureEdgeGapFromRoundoffTrim(edge, trim.ParameterCurve, face.NurbsForm, out gap, cancellationToken))
                throw;
            return true;
        }
    }

    private bool TryMeasureEdgeGapFromRoundoffTrim(BrepEdge edge, ICurve3d trim, BSplineSurface surface,
        out SurfaceGapSample<double> gap, CancellationToken cancellationToken)
    {
        gap = default;
        var maximum = default(SurfaceGapSample<double>);
        var tolerance = Math.Min(Tolerance, edge.Tolerance > 0 ? edge.Tolerance : Tolerance) / 16;
        var bounds = surface.ActiveSurfaceBounds;
        var sites = SurfaceGapQueries.SampleCurveParameters(edge.Curve, edge.Interval);
        foreach (var t in sites)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var point = edge.Curve.Evaluate(t, CurveGapQueries.SampleSide(edge.Curve, edge.Interval, t));
            var uv = EvaluateUv(trim, (t - edge.Interval.Min) / edge.Interval.Length);
            if (!TryReadRoundoffTrimFoot(surface, point, uv, tolerance, out var foot))
                return false;
            if (t == sites[0] || foot.Distance > maximum.Target.Distance)
                maximum = new(t, point, foot, SurfaceGapQueries.IsBoundaryDrop(surface, bounds, point, foot));
        }
        gap = maximum;
        return true;
    }

    private bool TryMeasureBlendEdgeGap(BrepEdge edge, ICurve3d? trim, ProceduralBlendSurface3d blend,
        out SurfaceGapSample<double> gap, CancellationToken cancellationToken)
    {
        gap = default;
        var maximum = default(SurfaceGapSample<double>);
        var closestWitnessTolerance = Math.Min(Tolerance, edge.Tolerance > 0 ? edge.Tolerance : Tolerance) / 16;
        var bounds = blend.Domain;
        var sites = SurfaceGapQueries.SampleCurveParameters(edge.Curve, edge.Interval);
        foreach (var t in sites)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var side = CurveGapQueries.SampleSide(edge.Curve, edge.Interval, t);
            var point = edge.Curve.Evaluate(t, side);
            Point2d? preferred = trim is null ? null : EvaluateUv(trim, (t - edge.Interval.Min) / edge.Interval.Length);
            if (!TryReadBlendGapWitness(blend, point, preferred, closestWitnessTolerance, out var drop, cancellationToken))
                return false;
            if (t == sites[0] || drop.Distance > maximum.Target.Distance)
                maximum = new(t, point, drop, SurfaceGapQueries.IsBoundaryDrop(blend, bounds, point, drop));
        }
        gap = maximum;
        return true;
    }

    private static bool TryReadBlendGapWitness(ProceduralBlendSurface3d blend, Point3d point, Point2d? preferred,
        double tolerance, out SurfacePointDrop drop, CancellationToken cancellationToken = default)
    {
        drop = default;
        var bounds = blend.Domain;
        try
        {
            if (preferred is { } hint)
            {
                var uv = bounds.Clamp(hint);
                var foot = blend.Evaluate(uv.X, uv.Y, SplineKnotSide.Left);
                var distance = point.OffsetFrom(foot).Length;
                if (distance <= tolerance)
                {
                    drop = new(uv, foot, distance, false);
                    return true;
                }
            }

            return blend.NurbsForm.TryDropPoint(point, out var seed, bounds) &&
                TryRefineProceduralFoot(blend, bounds, point, seed.Parameters, tolerance, requireOnSurface: false,
                    out drop, cancellationToken);
        }
        catch (ArithmeticException)
        {
            return false;
        }
    }
}
