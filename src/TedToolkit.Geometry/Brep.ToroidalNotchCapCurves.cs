// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep RestrictToroidalNotchCapCurves(ReadOnlySpan<BrepEdgeId> guides, CancellationToken token)
    {
        BrepEdge[]? edges = null;
        foreach (var id in guides)
        {
            token.ThrowIfCancellationRequested();
            var edge = GetEdge(id);
            if (edge is not { Curve: BSplineCurve original, CurveLabel: Circle3d } || edge.IsNativeBareLine == true)
                continue;

            if (ReadRestrictedCircularCarrier(id, original, token) is not { } active)
                continue;

            edges ??= (BrepEdge[])_edges.Clone();
            edges[id.Index] = edge with { Curve = active };
        }

        return edges is null ? this : new(_vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses,
            tolerance: Tolerance);
    }

    private BSplineCurve? ReadRestrictedCircularCarrier(BrepEdgeId id, BSplineCurve original, CancellationToken token)
    {
        var edge = GetEdge(id);
        var check = CheckEdgeGeometry(id, cancellationToken: token);
        if (check.Issues != BrepEdgeGeometryIssues.CoincidentSplineControls || check.CoincidentControlSpan is not { } span ||
            !(span.Max < edge.Interval.Min || edge.Interval.Max < span.Min))
            return null;

        // Keep the edge clock and certify the exact restriction before replacing its carrier.
        var active = original.Extract(edge.Interval);
        if (active.FindCoincidentControlSpan(SplineControlCoincidenceTolerance, token) is not null)
            return null;

        var scale = 1d;
        foreach (var control in active.ControlPoints)
            scale = Math.Max(scale, control.MaximumMagnitude);
        var budget = Math.Min(Tolerance, CertifiedGeometry.Gamma(1024) * scale);
        return CurveGapQueries.TryProveSplineCorrespondence(original, active, edge.Interval, budget, token, out var gap) &&
            gap <= budget ? active : null;
    }
}
