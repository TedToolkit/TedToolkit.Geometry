// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the ordinary Cone-cap tangent rib and intermediate-face allowance from
// blend/fillet_geom/p5.rs and blend/fillet_executive/session/surface.rs.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    // Builds the convex pass while preserving the concave guide for the next pass.
    private static bool TryConstructNativeCuspLead(Brep source, MixedRoundRing ring, double radius,
        double tolerance, CancellationToken cancellationToken, [NotNullWhen(true)] out Brep? lead, out BrepFaceId roundFace)
    {
        lead = null;
        roundFace = default;
        cancellationToken.ThrowIfCancellationRequested();
        if (ring.Beyond.HasValue || source.GetFace(ring.ConcaveWall) is not { SurfaceLabel: CylinderFaceLabel cylinder } cap ||
            !cap.Surface.LiesOnAnalyticSupport(new CylinderSurface3d(cylinder.Frame, cylinder.Radius)))
            return false;

        var zone = ReadNativeCuspApproximationTolerance(source, ring.Convex, cancellationToken);
        if (!(double.IsFinite(zone) && zone > 0 &&
                TryInsertOpenRound(source, ring.Convex, radius, out var prepared, out roundFace, tolerance) &&
                TryFitNativeCuspLeadRib(prepared, ring.Concave, roundFace, zone, radius, cancellationToken,
                    out var ribId, out var curve, out var filletUv, out var capUv, out var capFace) &&
                curve is not null && filletUv is not null && capUv is not null && capFace is not null))
            return false;

        var vertices = prepared.Vertices.ToArray();
        var edges = prepared.Edges.ToArray();
        var loops = prepared.Loops.ToArray();
        var faces = prepared.Faces.ToArray();
        var round = faces[roundFace.Index];
        var rib = edges[ribId.Index];
        var interval = new ParameterInterval(curve.DomainStart, curve.DomainEnd);
        if (round.Loops.Length != 1 || prepared.GetRadialEdgeUses(ribId).Length != 2)
            return false;

        edges[ribId.Index] = rib with { Curve = curve, Interval = interval };
        foreach (var use in prepared.GetRadialEdgeUses(ribId))
        {
            cancellationToken.ThrowIfCancellationRequested();
            var face = use.Face == roundFace ? round : capFace;
            var id = face.Loops[use.LoopIndex];
            var old = loops[id.Index];
            var trims = new BrepTrim[old.TrimCount];
            for (var i = 0; i < trims.Length; i++)
                trims[i] = old.GetTrim(i);
            BSplineCurve2d? uv;
            if (use.Face == roundFace)
                uv = BSplineCurve2d.FromPolynomialFit(filletUv);
            else if (!TryRetraceNativeCuspCapTrim(face.Surface, curve, capUv, zone, cancellationToken, out uv))
                return false;
            trims[use.TrimIndex] = trims[use.TrimIndex] with { ParameterCurve = uv };
            loops[id.Index] = new(trims, old.Vertex);
            faces[use.Face.Index] = face;
        }

        // The fillet intermediate body's native geometry allowance passes to
        // its four held boundaries and their vertices during insertion.
        foreach (var use in loops[round.Loops[0].Index].Edges)
        {
            var edge = edges[use.Edge.Index];
            edges[use.Edge.Index] = edge with { Tolerance = Math.Max(edge.Tolerance, zone) };
            if (edge.StartVertex is { } a)
                vertices[a.Index] = vertices[a.Index] with { Tolerance = Math.Max(vertices[a.Index].Tolerance, zone) };
            if (edge.EndVertex is { } b)
                vertices[b.Index] = vertices[b.Index] with { Tolerance = Math.Max(vertices[b.Index].Tolerance, zone) };
        }

        var radial = new BrepEdgeUseReference[]?[edges.Length];
        for (var i = 0; i < radial.Length; i++)
            radial[i] = prepared.GetAuthoredRadialUses(i);
        lead = new(vertices, edges, loops, faces, prepared.Shells.ToArray(), prepared.Regions.ToArray(), radial,
            tolerance: prepared.Tolerance);
        return true;
    }

    // blend/fillet_executive/p2.rs::set_fillet_parameters measures the actual
    // edge/face gap only when the edge allowance exceeds the body's tolerance.
    private static double ReadNativeCuspApproximationTolerance(Brep body, BrepEdgeId id, CancellationToken cancellationToken)
    {
        const double factor = 4;
        var stored = body.GetEdge(id).Tolerance;
        if (stored <= body.Tolerance)
            return factor * stored;

        var measured = false;
        var gap = 0d;
        foreach (var occurrence in body.GetRadialEdgeUses(id))
            if (body.TryGetMaximumEdgeFaceGap(occurrence, out var sample, cancellationToken) && sample.Target.Distance >= 0)
            {
                measured = true;
                gap = Math.Max(gap, sample.Target.Distance);
            }
        return factor * (measured ? Math.Min(stored, Math.Max(gap, body.Tolerance)) : stored);
    }
}
