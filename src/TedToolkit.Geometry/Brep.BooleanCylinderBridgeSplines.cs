// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Preserves a measurable carrier for the Boolean edge-overlap proof in topology/brep/validation/assert_valid/face.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep ComposeBooleanCylinderBridges(CancellationToken cancellationToken)
    {
        BrepEdge[]? edges = null;
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.Curve is not CurveOnSurface trace || edge.CurveLabel is not null ||
                edge.StartVertex is not { } start || edge.EndVertex is not { } end || start == end)
                continue;

            var uses = GetRadialEdgeUses(new(i));
            if (uses is not [var first, var second] || first.Face != second.Face || first.LoopIndex != second.LoopIndex ||
                first.IsUpper == second.IsUpper || GetFace(first.Face).SurfaceLabel is not CylinderFaceLabel)
                continue;

            var budget = Math.Min(edge.Tolerance, Tolerance) / 64;
            if (TryComposeCylinderBridge(trace, edge.Interval, budget, cancellationToken) is not { } carrier)
                continue;
            edges ??= (BrepEdge[])_edges.Clone();
            edges[i] = edge with { Curve = carrier };
        }
        return edges is null ? this : new(_vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }

    private static BSplineCurve? TryComposeCylinderBridge(CurveOnSurface trace, ParameterInterval range, double budget,
        CancellationToken cancellationToken)
    {
        var surface = trace.Surface;
        var parameters = trace.ParameterCurve;
        var chart = trace.SurfaceDomain;
        if (!(budget > 0 && double.IsFinite(budget)) || !trace.IsPlainSectionLift || chart != surface.ActiveSurfaceBounds ||
            !((surface.DegreeU, surface.DegreeV) is (2, 1) or (1, 2)) || surface.Weights.IsEmpty ||
            surface.ControlPointCountU != surface.DegreeU + 1 || surface.ControlPointCountV != surface.DegreeV + 1 ||
            range != new ParameterInterval(trace.DomainStart, trace.DomainEnd) ||
            parameters.Degree != 3 || !parameters.IsClamped || parameters.ControlPoints.Length != 4)
            return null;

        var uv = Bounds2d.Empty;
        foreach (var point in parameters.ControlPoints)
        {
            var position = new Point2d(point.X, point.Y);
            if (!chart.Contains(position))
                return null;
            uv = uv.Include(position);
        }
        if (!(uv.Width > 0 && uv.Height > 0))
            return null;

        try
        {
            var (boundary, _) = surface.ComposeHomogeneousTrim(parameters);
            if (!boundary.TryToBSplineCurve(out var raw) || !raw.IsClamped ||
                raw.DomainStart != range.Min || raw.DomainEnd != range.Max)
                return null;

            // Keep the existing terminal positions even if projection of homogeneous controls
            // rounds differently. Certify the resulting spline against the untouched lift.
            var start = trace.Evaluate(range.Min);
            var end = trace.Evaluate(range.Max, SplineKnotSide.Left);
            var controls = raw.ControlPoints.ToArray();
            controls[0] = start;
            controls[^1] = end;
            var carrier = new BSplineCurve(raw.Degree, controls, raw.Knots, raw.Weights);
            if (carrier.Evaluate(range.Min) != start || carrier.Evaluate(range.Max, SplineKnotSide.Left) != end ||
                !carrier.TryBoundLiftGap(parameters, surface, out var gap, range, resolution: budget / 16,
                    sufficientBound: budget, cancellationToken: cancellationToken) || !(gap <= budget))
                return null;
            return carrier;
        }
        catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
        {
            return null;
        }
    }
}
