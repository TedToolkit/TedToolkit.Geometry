// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts update_tolerances_after_boolean and centre_wide_vertices in topology/brep/validation/wide_vertices.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Recenters wide vertices on incident curve ends before the ordinary tolerance update.</summary>
    /// <param name="cancellationToken">Cancels the search and the subsequent tolerance update.</param>
    /// <returns>The candidate boolean result with repaired points and tolerances, and its measured tolerance gaps.</returns>
    /// <remarks>A vertex at or above a thousand times the body tolerance is eligible. A move is kept when its
    /// required tolerance is below that threshold and covers all incident spatial and UV trim endpoints together
    /// with the updated edge zones. The input snapshot is immutable.</remarks>
    /// <exception cref="OperationCanceledException">The calculation was canceled.</exception>
    public BrepToleranceUpdate UpdateTolerancesAfterBoolean(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var limit = WideVertexToleranceRatio * Tolerance;
        if (!_vertices.Any(vertex => vertex.Tolerance >= limit))
            return UpdateTolerances(cancellationToken);

        var vertices = _vertices;
        var edges = _edges;
        var edgeUses = WalkEdgeUses();
        var vertexEnds = new List<(BrepEdgeId Edge, bool IntrinsicEnd)>?[_vertices.Length];
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var edge = _edges[i];
            if (edge.StartVertex is { } start)
                (vertexEnds[start.Index] ??= []).Add((new(i), false));
            if (edge.EndVertex is { } end)
                (vertexEnds[end.Index] ??= []).Add((new(i), true));
        }

        for (var i = 0; i < vertices.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (vertices[i].Tolerance < limit || vertexEnds[i] is not { Count: >= 2 } ends ||
                !TryCenter(ends, out var center, out var required, out var spread))
                continue;
            if (ReferenceEquals(vertices, _vertices))
                vertices = (BrepVertex[])_vertices.Clone();
            foreach (var (id, _) in ends)
            {
                var edge = edges[id.Index];
                if (edge.Tolerance >= spread)
                    continue;
                if (ReferenceEquals(edges, _edges))
                    edges = (BrepEdge[])_edges.Clone();
                edges[id.Index] = edge with { Tolerance = spread };
                GrowNeighbor(edge.StartVertex, spread);
                GrowNeighbor(edge.EndVertex, spread);
            }
            vertices[i] = vertices[i] with { Point = center, Tolerance = required };
        }

        var centered = ReferenceEquals(vertices, _vertices) ? this :
            new Brep(vertices, edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
        return centered.UpdateTolerances(cancellationToken);

        void GrowNeighbor(BrepVertexId? id, double spread)
        {
            if (id is { } vertex && vertices[vertex.Index].Tolerance < spread)
                vertices[vertex.Index] = vertices[vertex.Index] with { Tolerance = spread };
        }

        bool TryCenter(List<(BrepEdgeId Edge, bool IntrinsicEnd)> ends, out Point3d center, out double required,
            out double spread)
        {
            center = default;
            required = Tolerance;
            spread = 0;
            try
            {
                var bounds = Bounds3d.Empty;
                var points = new Point3d[ends.Count];
                for (var j = 0; j < ends.Count; j++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var (id, end) = ends[j];
                    var edge = edges[id.Index];
                    var point = edge.Curve.Evaluate(end ? edge.Interval.Max : edge.Interval.Min,
                        end ? SplineKnotSide.Left : SplineKnotSide.Right);
                    if (!point.IsFinite)
                        return false;
                    points[j] = point;
                    bounds = bounds.Include(point);
                    required = Math.Max(required, edge.Tolerance);
                }
                spread = bounds.Size.Length;
                center = bounds.Midpoint;
                required = Math.Max(required, spread);
                if (!(required < limit))
                    return false;
                for (var j = 0; j < ends.Count; j++)
                    required = Math.Max(required, 2 * points[j].OffsetFrom(center).Length);

                // Defer all edits until the projected face gaps and the authored trim endpoints agree.
                var trimDistances = new List<(BrepEdgeId Edge, double Distance)>();
                foreach (var (id, intrinsicEnd) in ends)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    if (edgeUses[id.Index] is not { } uses)
                        continue;
                    foreach (var occurrence in uses)
                    {
                        var face = GetFace(occurrence.Face);
                        var trim = GetLoop(face.Loops[occurrence.LoopIndex]).GetTrim(occurrence.TrimIndex);
                        var atEnd = intrinsicEnd != trim.IsReversed;
                        if (!TryProjectVertexToFace(face, center, trim, atEnd, out var foot))
                            return false;
                        required = Math.Max(required, 2 * foot.Distance);
                        if (trim.ParameterCurve is not null)
                        {
                            var uv = EvaluateParameterTrim(trim, atEnd ? 1 : 0);
                            var point = new BrepFaceSurface3d(face).Evaluate(uv);
                            trimDistances.Add((id, point.OffsetFrom(center).Length));
                        }
                    }
                }
                if (!(required < limit && double.IsFinite(required)))
                    return false;
                foreach (var (edge, distance) in trimDistances)
                    if (!(distance <= required + Math.Max(edges[edge.Index].Tolerance, spread)))
                        return false;
                return true;
            }
            catch (ArithmeticException)
            {
                return false;
            }
            catch (ArgumentOutOfRangeException)
            {
                return false;
            }
        }
    }
}
