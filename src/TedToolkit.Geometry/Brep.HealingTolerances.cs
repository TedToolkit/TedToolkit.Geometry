// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/heal_data/p2.rs::fix_tol_sizes.

namespace TedToolkit.Geometry;

/// <summary>The result of normalizing a body's local tolerances.</summary>
/// <param name="Body">The updated immutable snapshot.</param>
/// <param name="Analysis">The measurements and findings on the input snapshot.</param>
/// <param name="ModelSizeEstimate">The size class selected from the longest nondegenerate edge.</param>
public sealed record BrepHealingToleranceUpdate(Brep Body, BrepHealingAnalysis Analysis, double ModelSizeEstimate);

public sealed partial class Brep
{
    /// <summary>Normalizes body and entity tolerances using the measured healing properties.</summary>
    /// <param name="cancellationToken">Cancels geometry measurements or application of the tolerance updates.</param>
    /// <returns>The updated snapshot and the source measurements, in unchanged topology order.</returns>
    /// <remarks>Faces, edges and vertices are updated in that order against a fresh reference size class.
    /// Entities with incomplete measurements keep their authored zone apart from required increases from a repaired face.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepHealingToleranceUpdate NormalizeHealingTolerances(CancellationToken cancellationToken = default)
    {
        var analysis = AnalyzeHealing(cancellationToken);
        var estimate = HealingModelSize(analysis.Edges.IsEmpty ? 50 : analysis.LongestEdge);
        var tolerance = ModelingTolerance.ZoneFromSize(estimate);
        var hasSizeClassTolerance = tolerance > 0 && double.IsFinite(tolerance);
        if (!hasSizeClassTolerance)
        {
            var size = GetBounds().Size.Length;
            tolerance = DefaultTolerance * (size > 0 && size < 1e15 ? size : 1);
        }

        var vertices = (BrepVertex[])_vertices.Clone();
        var edges = (BrepEdge[])_edges.Clone();
        var faces = (BrepFace[])_faces.Clone();
        var changed = tolerance != Tolerance;
        // The native size-class setter itself installs a new body tolerance. Its
        // subsequent tolerance setter cascades only when it has a different value.
        if (changed && (tolerance == DefaultTolerance || !hasSizeClassTolerance))
        {
            for (var i = 0; i < vertices.Length; i++)
                GrowVertex(new(i), tolerance);
            for (var i = 0; i < edges.Length; i++)
                if (edges[i].Tolerance < tolerance)
                    GrowEdge(new(i), tolerance);
            for (var i = 0; i < faces.Length; i++)
                if (faces[i].Tolerance < tolerance)
                    SetFace(new(i));
        }
        foreach (var face in analysis.Faces)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (NeedsHealingTolerance(face.Findings))
                SetFace(face.Face);
        }

        var edgeFloor = 1000 * tolerance;
        foreach (var edge in analysis.Edges)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!NeedsHealingTolerance(edge.Findings))
                continue;
            var occurrenceFaces = GetRadialEdgeUses(edge.Edge).ToArray().Select(use => use.Face).Distinct().ToArray();
            var incident = occurrenceFaces.Select(face => faces[face.Index].Tolerance).DefaultIfEmpty().Max();
            var loopGap = edge.LoopGap?.Distance ?? 0;
            var faceGap = edge.FaceGap?.Distance ?? 0;
            var zone = HealingTolerance(tolerance, loopGap, faceGap, incident);
            if (faceGap > zone)
                zone = HealingGapGain * faceGap;
            if (zone >= edgeFloor && double.IsFinite(edgeFloor) && occurrenceFaces.Length != 0 &&
                TryBoundHealingEdgeGap(edge.Edge, occurrenceFaces, edgeFloor, out var bound, cancellationToken))
            {
                var covered = Math.Max(Math.Max(Math.Max(bound, faceGap), HealingGapGain * loopGap / 2), Math.Max(incident, tolerance));
                if (covered < edgeFloor)
                    zone = covered;
            }
            if (double.IsFinite(zone) && zone != edges[edge.Edge.Index].Tolerance)
            {
                edges[edge.Edge.Index] = edges[edge.Edge.Index] with { Tolerance = zone };
                changed = true;
            }
        }

        var incidentZones = new double[vertices.Length];
        foreach (var edge in edges)
        {
            if (edge.StartVertex is { } start)
                incidentZones[start.Index] = Math.Max(incidentZones[start.Index], edge.Tolerance);
            if (edge.EndVertex is { } end)
                incidentZones[end.Index] = Math.Max(incidentZones[end.Index], edge.Tolerance);
        }
        foreach (var vertex in analysis.Vertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!NeedsHealingTolerance(vertex.Findings))
                continue;
            var edgeGap = vertex.EdgeGap?.Distance ?? 0;
            var faceGap = vertex.FaceGap?.Distance ?? 0;
            var zone = HealingTolerance(tolerance, edgeGap, faceGap, incidentZones[vertex.Vertex.Index]);
            var twiceGap = 2 * Math.Max(edgeGap, faceGap);
            var candidate = HealingGapGain * twiceGap;
            if (twiceGap > zone && candidate < 2 * edgeFloor)
                zone = candidate;
            if (double.IsFinite(zone) && zone != vertices[vertex.Vertex.Index].Tolerance)
            {
                vertices[vertex.Vertex.Index] = vertices[vertex.Vertex.Index] with { Tolerance = zone };
                changed = true;
            }
        }

        var result = changed ? new Brep(vertices, edges, _loops, faces, _shells, _regions, _authoredRadialUses,
            tolerance: tolerance) : this;
        return new(result, analysis, estimate);

        void SetFace(BrepFaceId id)
        {
            var face = faces[id.Index];
            if (face.Tolerance != tolerance)
            {
                faces[id.Index] = face.WithTolerance(tolerance);
                changed = true;
            }
            foreach (var loop in face.Loops)
                foreach (var use in GetLoop(loop).Edges)
                    GrowEdge(use.Edge, tolerance);
        }

        void GrowEdge(BrepEdgeId id, double floor)
        {
            var edge = edges[id.Index];
            if (edge.Tolerance >= floor)
                return;
            edges[id.Index] = edge with { Tolerance = floor };
            changed = true;
            if (edge.StartVertex is { } first)
                GrowVertex(first, floor);
            if (edge.EndVertex is { } last)
                GrowVertex(last, floor);
        }

        void GrowVertex(BrepVertexId id, double floor)
        {
            var vertex = vertices[id.Index];
            if (vertex.Tolerance < floor)
            {
                vertices[id.Index] = vertex with { Tolerance = floor };
                changed = true;
            }
        }
    }

    private bool TryBoundHealingEdgeGap(BrepEdgeId edge, BrepFaceId[] faces, double limit, out double bound,
        CancellationToken cancellationToken)
    {
        bound = 0;
        var spatial = GetEdge(edge);
        // SolidCore edge::create_trimmed_nurbs_curve slices the edge's existing NURB.
        // A bare Line has no stored NURB to certify over a positive interval.
        if (spatial.IsNativeBareLine == true || spatial.Curve is LineSegment3d or Line3d)
            return false;
        var curve = spatial.Curve;
        foreach (var face in faces)
        {
            if (!TryBoundCurveToFaceGap(face, curve, out var distance, spatial.Interval, resolution: limit / 100,
                    sufficientBound: limit, cancellationToken: cancellationToken))
                return false;
            var deviation = GetFace(face).ProceduralBlend?.FormDeviationBound ?? 0;
            if (deviation > 0)
                distance = Math.BitIncrement(distance + deviation);
            bound = Math.Max(bound, distance);
        }
        return double.IsFinite(bound);
    }

    private static double HealingModelSize(double longest) => longest switch
    {
        > .5 and <= 500 => 50,
        > 500 and <= 50000 => 5000,
        > .005 and <= .5 => .05,
        > 50000 and <= 5e6 => 500000,
        > .00005 and <= .005 => .0005,
        _ => longest,
    };

    private double GetFaceGapTolerance(BrepFace face) => face.Tolerance > 0 ? face.Tolerance : Tolerance;
}
