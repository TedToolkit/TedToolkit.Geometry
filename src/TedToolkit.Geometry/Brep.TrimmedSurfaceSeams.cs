// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/trimming_tools.rs::split_at_seams for spatial trim construction.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep CloseRecoveredPeriodicTrims(SurfaceSeamDirections periodic, double tolerance, CancellationToken cancellationToken)
    {
        var id = new BrepFaceId(0);
        var face = GetFace(id);
        var aligned = this;
        if (face.Loops.Length > 1 && !TryLiftPeriodicFaceLoops(id, face, out aligned, cancellationToken, periodic))
            throw new ArithmeticException("The inner trims cannot be placed in the outer trim's periodic chart.");
        var crossing = SurfaceSeamDirections.None;
        var domain = face.Surface.ActiveSurfaceBounds;
        var padding = FaceUvRegion.ReadResolution(domain) * 8;
        foreach (var loopId in face.Loops)
        {
            var loop = aligned.GetLoop(loopId);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var uv = loop.GetTrim(i).ParameterCurve;
                var curve = BrepCurveGeometry.ToBoundedSpline(uv, new(uv.DomainStart, uv.DomainEnd), tolerance);
                foreach (var p in curve.ControlPoints)
                {
                    if ((periodic & SurfaceSeamDirections.U) != 0 && !domain.U.Contains(p.X, padding))
                        crossing |= SurfaceSeamDirections.U;
                    if ((periodic & SurfaceSeamDirections.V) != 0 && !domain.V.Contains(p.Y, padding))
                        crossing |= SurfaceSeamDirections.V;
                }
            }
        }
        var result = aligned;
        if (crossing == SurfaceSeamDirections.Both)
        {
            if (!aligned.TryPartitionFaceAtPeriodicSeams(id, out result, out _, cancellationToken))
                throw new ArithmeticException("The spatial trim could not be divided across both periodic seams.");
            result = result.RestrictPeriodicTrimEdges(cancellationToken);
        }
        else if (crossing != SurfaceSeamDirections.None)
        {
            var axis = crossing == SurfaceSeamDirections.U ? SurfaceParameterAxis.U : SurfaceParameterAxis.V;
            if (!aligned.TryPartitionFaceAtPeriodicSeam(id, axis, out result, out _, cancellationToken))
                throw new ArithmeticException("The spatial trim could not be divided across the periodic seam.");
        }
        var edges = Enumerable.Range(0, result.Edges.Length).Select(index => new BrepEdgeId(index));
        return result.TryMeasureBoundarySplitJunctions(0, edges, out var measured, cancellationToken) ? measured :
            throw new ArithmeticException("A spatial trim junction could not be measured within tolerance.");
    }

    private Brep RestrictPeriodicTrimEdges(CancellationToken cancellationToken)
    {
        // The first seam can temporarily have a lifted isocurve joined at the
        // transverse seam. Its children need only their respective knot spans.
        var edges = (BrepEdge[])_edges.Clone();
        for (var index = 0; index < edges.Length; index++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = edges[index];
            if (edge.Curve is BSplineCurve spline && !edge.Interval.HasSameBounds(spline.DomainStart, spline.DomainEnd))
                edges[index] = edge with { Curve = spline.Extract(edge.Interval) };
        }
        return new(_vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    internal bool CertifyTrimmedSurfaceLifts(double tolerance, CancellationToken cancellationToken)
    {
        foreach (var face in _faces)
            if (!CertifyFaceTrimLifts(face, tolerance, cancellationToken))
                return false;
        return true;
    }

    private bool CertifyFaceTrimLifts(BrepFace face, double tolerance, CancellationToken cancellationToken, bool requireExact = false)
    {
        // Continue refining a bound just above the requested tolerance.
        var resolution = tolerance / 4;
        foreach (var id in face.Loops)
        {
            var loop = GetLoop(id);
            for (var i = 0; i < loop.TrimCount; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var trim = loop.GetTrim(i);
                if (trim.Edge is not { } edgeId)
                    continue;
                var edge = GetEdge(edgeId);
                // The gap proof accepts a subinterval. Keep its original knots, especially
                // when a seam cut is only a few ulps away from a spatial knot.
                var spatial = edge.Curve switch
                {
                    BSplineCurve => edge.Curve,
                    HomogeneousBSplineCurve when requireExact => edge.Curve,
                    _ when requireExact => BrepCurveGeometry.ReadExactAffineSpline(edge.Curve, edge.Interval)?.Reparameterize(edge.Interval),
                    _ => BrepCurveGeometry.ToBoundedSpline(edge, tolerance).Reparameterize(edge.Interval),
                };
                var uv = requireExact ? BrepCurveGeometry.ReadExactAffineSpline(trim.ParameterCurve, edge.Interval)?.Reparameterize(edge.Interval) :
                    BrepCurveGeometry.ToBoundedSpline(trim.ParameterCurve, edge.Interval, tolerance);
                if (spatial is null || uv is null || !spatial.TryBoundLiftGap(uv, face.Surface, out var gap, edge.Interval,
                        resolution: resolution, sufficientBound: tolerance, cancellationToken: cancellationToken) || gap > tolerance)
                    return false;
            }
        }
        return true;
    }
}
