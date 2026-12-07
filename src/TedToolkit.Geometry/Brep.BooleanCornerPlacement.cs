// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts place_vertices_on_face_corners in boolean/merge/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep PlaceBooleanFaceCorners(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var intersectionTolerance = 2 * Tolerance;
        if (!(intersectionTolerance > 0 && double.IsFinite(intersectionTolerance)) ||
            !_vertices.Any(vertex => vertex.Tolerance > intersectionTolerance) || !IsManifoldSolid)
            return this;

        var uses = WalkEdgeUses();
        var corners = new List<BooleanCornerUse>?[_vertices.Length];
        for (var i = 0; i < _edges.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (uses[i] is not { } occurrences)
                continue;
            var edge = _edges[i];
            Register(edge.StartVertex, atMaximum: false);
            Register(edge.EndVertex, atMaximum: true);

            void Register(BrepVertexId? vertex, bool atMaximum)
            {
                if (vertex is not { } id || !(_vertices[id.Index].Tolerance > intersectionTolerance))
                    return;
                var parameter = atMaximum ? edge.Interval.Max : edge.Interval.Min;
                var point = edge.Curve.Evaluate(parameter, atMaximum ? SplineKnotSide.Left : SplineKnotSide.Right);
                var entries = corners[id.Index] ??= [];
                foreach (var use in occurrences)
                {
                    var face = GetFace(use.Face);
                    var trim = GetLoop(face.Loops[use.LoopIndex]).GetTrim(use.TrimIndex);
                    entries.Add(new(face, trim, atMaximum != trim.IsReversed, point));
                }
            }
        }

        BrepVertex[]? vertices = null;
        for (var i = 0; i < corners.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (corners[i] is not { Count: > 0 } entries ||
                ReadCandidate(_vertices[i], entries) is not { } point)
                continue;
            vertices ??= (BrepVertex[])_vertices.Clone();
            vertices[i] = vertices[i] with { Point = point };
        }
        return vertices is null ? this : new(vertices, _edges, _loops, _faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);

        Point3d? ReadCandidate(BrepVertex vertex, List<BooleanCornerUse> entries)
        {
            try
            {
                if (Project(vertex.Point) is not { } original || original.All(foot => Fits(vertex.Point, foot, intersectionTolerance)))
                    return null;
                var allowance = vertex.Tolerance / 2;
                var seed = vertex.Point;
                // If the incident curves end at one corner, start there. Otherwise use
                // the assembled vertex to keep its position along any shared ridge.
                var first = entries[0].EdgeEnd;
                if (Fits(vertex.Point, first, allowance) &&
                    entries.All(entry => Fits(first, entry.EdgeEnd, 1e-6 * intersectionTolerance)))
                    seed = first;
                if (BooleanCornerPlacement.FindCandidate(seed, 1e-6 * intersectionTolerance, Project, cancellationToken) is not { } point ||
                    !Fits(vertex.Point, point, allowance) || entries.Any(entry => !Fits(point, entry.EdgeEnd, allowance)) ||
                    Project(point) is not { } moved || moved.Any(foot => !Fits(point, foot, Math.Min(allowance, intersectionTolerance))))
                    return null;
                return point;
            }
            catch (Exception error) when (error is ArithmeticException or ArgumentException or NotSupportedException)
            {
                return null;
            }

            Point3d[]? Project(Point3d point)
            {
                var feet = new Point3d[entries.Count];
                for (var i = 0; i < entries.Count; i++)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var use = entries[i];
                    if (!TryProjectVertexToFace(use.Face, point, use.Trim, use.AtEnd, out var foot))
                        return null;
                    feet[i] = foot.Point;
                }
                return feet;
            }
        }

        static bool Fits(Point3d a, Point3d b, double allowance) =>
            a.TryGetDistance(b, out var distance) && ((RoundedInterval)distance.Value + distance.ErrorBound).High <= allowance;
    }

    private readonly record struct BooleanCornerUse(BrepFace Face, BrepTrim Trim, bool AtEnd, Point3d EdgeEnd);
}
