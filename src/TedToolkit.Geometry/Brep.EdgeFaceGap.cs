// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/edgeuse/p1.rs::calc_max_edge_face_gap and heal/gap.rs::EdgeFaceGap.

namespace TedToolkit.Geometry;

/// <summary>A spatial edge with a single-point interval has no length over which to measure a face gap.</summary>
/// <param name="Parameter">The edge parameter shared by the two endpoints of the interval.</param>
public readonly record struct BrepDegenerateEdgeIntervalRefusal(double Parameter);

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
        CancellationToken cancellationToken = default) =>
        TryGetMaximumEdgeFaceGapWithRefusal(edgeUse, out gap, out _, cancellationToken);

    /// <summary>Estimates the largest separation of a spatial edge occurrence from its face support and reports a single-point interval.</summary>
    /// <param name="edgeUse">The occurrence in the face's natural loop order.</param>
    /// <param name="gap">The maximum sampled gap and its edge and surface witnesses on success.</param>
    /// <param name="refusal">The parameter of a finite single-point edge interval, or <see langword="null"/> otherwise.</param>
    /// <param name="cancellationToken">Cancels the scan between sites.</param>
    /// <inheritdoc cref="TryGetMaximumEdgeFaceGap" path="/returns|/remarks|/exception"/>
    public bool TryGetMaximumEdgeFaceGapWithRefusal(BrepEdgeUseReference edgeUse, out SurfaceGapSample<double> gap,
        out BrepDegenerateEdgeIntervalRefusal? refusal, CancellationToken cancellationToken = default)
    {
        var (face, trim, edge) = RequireFaceEdgeUse(edgeUse, new(edgeUse.Face, false), 0);
        cancellationToken.ThrowIfCancellationRequested();
        gap = default;
        refusal = null;
        if (!(edge.Interval.Length > 0))
        {
            if (edge.Interval.Min == edge.Interval.Max && double.IsFinite(edge.Interval.Min))
                refusal = new(edge.Interval.Min);
            return false;
        }
        if (face.ProceduralBlend is { } blend)
            return TryMeasureBlendEdgeGap(edge, trim.ParameterCurve, blend, out gap, cancellationToken);
        if (TryMeasureAffineRulingGap(face, edge, trim.ParameterCurve, out gap))
            return true;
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

    private static bool TryMeasureAffineRulingGap(BrepFace face, BrepEdge edge, ICurve3d? trim,
        out SurfaceGapSample<double> gap)
    {
        gap = default;
        var surface = face.NurbsForm;
        if (edge.Curve is not LineSegment3d line || edge.Interval != new ParameterInterval(0, 1) ||
            face.Plane is not null || face.ProceduralSweep is not null || face.DraftedSurface is not null ||
            face.OffsetDefinition is not null || surface.DegreeV != 1 || surface.ControlPointCountV != 2 ||
            !surface.Weights.IsEmpty || !surface.KnotsV.SequenceEqual([0, 0, 1, 1]) ||
            trim is null || trim.DomainStart != 0 || trim.DomainEnd != 1 ||
            BrepCurveGeometry.ReadExactAffineSpline(trim, edge.Interval) is not { Degree: 1, ControlPoints.Length: 2 } guide ||
            !guide.Knots.SequenceEqual([0, 0, 1, 1]) ||
            !guide.Weights.IsEmpty && !(guide.Weights[0] > 0 && guide.Weights[0] == guide.Weights[1]))
            return false;

        var domain = surface.ActiveSurfaceBounds;
        var beginning = guide.ControlPoints[0];
        var ending = guide.ControlPoints[1];
        var forward = beginning.Y == 0 && ending.Y == 1;
        var knots = surface.KnotsU;
        var degree = surface.DegreeU;
        var atStart = beginning.X == domain.U.Min && knots[0] == domain.U.Min && knots[degree + 1] > domain.U.Min;
        var atEnd = beginning.X == domain.U.Max && knots[^1] == domain.U.Max && knots[^(degree + 2)] < domain.U.Max;
        if (beginning.Z != 0 || ending.Z != 0 || beginning.X != ending.X || (!atStart && !atEnd) ||
            !forward && !(beginning.Y == 1 && ending.Y == 0))
            return false;

        // At the clamped U end, both the span and its lifted guide are affine in
        // the same clock. The norm of their residual is bounded by its endpoint maximum.
        var row = atStart ? 0 : surface.ControlPointCountU - 1;
        var first = surface.ControlPoints[2 * row + (forward ? 0 : 1)];
        var last = surface.ControlPoints[2 * row + (forward ? 1 : 0)];
        if (!line.Start.TryGetDistance(first, out var startDistance) || !line.End.TryGetDistance(last, out var endDistance) ||
            !(Bound(startDistance) <= edge.Tolerance && Bound(endDistance) <= edge.Tolerance))
            return false;

        var maximumAtEnd = endDistance.Value > startDistance.Value;
        var uv = maximumAtEnd ? ending : beginning;
        var point = maximumAtEnd ? line.End : line.Start;
        var foot = new SurfacePointDrop(new(uv.X, uv.Y), maximumAtEnd ? last : first,
            maximumAtEnd ? endDistance.Value : startDistance.Value, false);
        gap = new(maximumAtEnd ? 1 : 0, point, foot, SurfaceGapQueries.IsBoundaryDrop(surface, domain, point, foot));
        return true;

        // This uses the same endpoint certificate that sizes the ruled wall's connector zone.
        static double Bound(DistanceWithError distance) => distance == default ? 0 :
            Math.BitIncrement(distance.Value + distance.ErrorBound);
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
