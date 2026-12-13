// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/stitch/p2.rs::do_stitching's split pass and p1.rs::test_and_split_edge.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    internal readonly record struct SweepBoundarySplit(BrepVertexId Probe, BrepVertexId NewVertex,
        BrepEdgeId Previous, BrepEdgeId Kept, BrepEdgeId Created, double Parameter);

    // A boxed sweep's straight boundary forms have no alternate closest-point branch. Each
    // candidate split creates its own vertex before the later vertex-glue pass.
    internal static Brep SplitPlanarSweepVertices(Brep body, ReadOnlySpan<BrepVertexId> sourceVertices,
        ReadOnlySpan<BrepEdgeId> sourceEdges, Func<BrepEdgeId, bool> primaryIncreasing,
        ICollection<SweepBoundarySplit> splits, double tolerance, CancellationToken cancellationToken)
    {
        var tree = new SpatialTree<SweepIndexedEdge>(body.GetBounds(BrepBoundsMode.Tight));
        foreach (var edge in sourceEdges)
            tree.Add(body.GetEdgeBounds(edge, BrepBoundsMode.Tight), new(edge, primaryIncreasing(edge)));

        foreach (var id in sourceVertices)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertex = body.GetVertex(id);
            var search = new Bounds3d(vertex.Point).Expand(tolerance);
            var candidates = tree.Query(search).Select(entry => entry.Item!).ToArray();
            foreach (var indexed in candidates)
            {
                var previous = indexed.Edge;
                var edge = body.GetEdge(previous);
                if (edge.StartVertex is not { } start || edge.EndVertex is not { } end)
                    throw new InvalidOperationException("A boxed sweep boundary edge needs both vertices.");
                var zone = Math.Max(tolerance, vertex.Tolerance + edge.Tolerance);
                var drop = edge.Curve.DropPoint(vertex.Point, new(DistanceTolerance: zone), edge.Interval).Solution;
                if (drop is not { } result || result.Distance > zone)
                    continue;
                var parameter = result.Parameters.Min;
                if (parameter < edge.Interval.Min + 1e-12 || parameter > edge.Interval.Max - 1e-12)
                    continue;
                var jet = edge.Curve.EvaluateJet(parameter, SplineKnotSide.Left);
                var speed = Math.Sqrt(jet.FirstDerivative.LengthSquared);
                var margin = zone / speed * 20;
                if (!(speed > .1 && parameter >= edge.Interval.Min + margin && parameter <= edge.Interval.Max - margin) &&
                    (Distance(jet.Position, body.GetVertex(start).Point) <= zone ||
                     Distance(jet.Position, body.GetVertex(end).Point) <= zone))
                    continue;

                var increasing = indexed.PrimaryIncreasing;
                var newVertex = new BrepVertexId(body.Vertices.Length);
                BrepVertex[] vertices = [.. body.Vertices, new(jet.Position) { Tolerance = Math.Max(vertex.Tolerance, edge.Tolerance) }];
                var cuts = new Dictionary<BrepEdgeId, List<(double Parameter, BrepVertexId Vertex)>>
                {
                    [previous] = [(parameter, newVertex)],
                };
                var edit = body.ApplyBoundarySplits(vertices, cuts, cancellationToken, preserveMatchedTrimParameters: true);
                body = edit.Body;
                var children = edit.EdgePieces[previous];
                var kept = children[increasing ? 0 : 1];
                var created = children[increasing ? 1 : 0];
                indexed.Edge = kept;
                tree.Add(body.GetEdgeBounds(created, BrepBoundsMode.Tight), new(created, increasing));
                splits.Add(new(id, newVertex, previous, kept, created, parameter));
            }
        }
        return body;

        static double Distance(Point3d first, Point3d second) => Math.Sqrt(first.OffsetFrom(second).LengthSquared);
    }

    private sealed class SweepIndexedEdge(BrepEdgeId edge, bool primaryIncreasing)
    {
        internal BrepEdgeId Edge { get; set; } = edge;
        internal bool PrimaryIncreasing { get; } = primaryIncreasing;
    }
}
