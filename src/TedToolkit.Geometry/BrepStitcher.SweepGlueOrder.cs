// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the edge-glue control order in heal/stitch/p2.rs::glue_edges_at_vertex.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    internal enum SweepGlueResult { Skipped, KeptFirst, KeptSecond, FirstRemoved, SecondRemoved }

    // The whole-body sweep stitch has no candidate restriction, uses the summed vertex
    // tolerances when larger than the stitch tolerance, and allows non-manifold joins.
    internal static void GlueSweepVerticesInSourceOrder(ReadOnlySpan<BrepVertexId> vertices,
        Func<BrepVertexId, BrepVertex> getVertex, double tolerance,
        Func<BrepVertexId, BrepVertexId, double, SweepGlueResult> glue,
        CancellationToken cancellationToken)
    {
        var axis = 1 / Math.Sqrt(3);
        var parameters = new double[vertices.Length];
        for (var i = 0; i < vertices.Length; i++)
        {
            var point = getVertex(vertices[i]).Point;
            parameters[i] = axis * point.X + axis * point.Y + axis * point.Z;
        }
        var order = SortSweepVertices(parameters);
        var marked = new bool[vertices.Length];
        var coincident = new List<BrepVertexId>();
        for (var i = 0; i < order.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var index = order[i];
            if (marked[index])
                continue;
            marked[index] = true;
            var vertex = vertices[index];
            var first = getVertex(vertex);
            coincident.Clear();
            for (var j = i + 1; j < order.Length; j++)
            {
                var next = order[j];
                if (marked[next])
                    continue;
                var other = getVertex(vertices[next]);
                var zone = Math.Max(tolerance, other.Tolerance + first.Tolerance);
                if (parameters[next] - parameters[index] > zone)
                    break;
                if (SourceVertexDistance(first.Point, other.Point) < zone)
                {
                    marked[next] = true;
                    coincident.Add(vertices[next]);
                }
            }

            foreach (var other in coincident)
            {
                var gap = SourceVertexDistance(getVertex(vertex).Point, getVertex(other).Point);
                if (glue(vertex, other, gap) == SweepGlueResult.KeptSecond)
                    vertex = other;
            }
        }

        static double SourceVertexDistance(Point3d first, Point3d second) => Math.Sqrt(first.OffsetFrom(second).LengthSquared);
    }

    private static int[] SortSweepVertices(ReadOnlySpan<double> parameter)
    {
        // The source appends a tie at the greatest projection, prepends a tie at the least
        // projection, and inserts before an equal interior value. Stable sorting changes these ties.
        var order = new List<int>(parameter.Length);
        for (var i = 0; i < parameter.Length; i++)
        {
            var target = parameter[i];
            if (order.Count == 0 || target >= parameter[order[^1]])
            {
                order.Add(i);
                continue;
            }
            if (target <= parameter[order[0]])
            {
                order.Insert(0, i);
                continue;
            }
            var low = 0;
            var high = order.Count - 1;
            while (low + 1 < high)
            {
                var middle = (low + high) / 2;
                if (target > parameter[order[middle]])
                    low = middle;
                else
                    high = middle;
            }
            order.Insert(high, i);
        }
        return [.. order];
    }

    // Vertex and incident edge enumeration are the live native-order lists after vertex gluing.
    // The edit supplies the source midpoint/distance checks, sweep-map keep choice, and radial move.
    // Separating them from the scheduling keeps a successful, skipped or partly failed glue distinct.
    internal static void GlueSweepEdgesInVertexOrder(ReadOnlySpan<BrepVertexId> vertices,
        Func<BrepVertexId, BrepEdgeId[]> readIncidentEdges, Func<int> readEdgeCount,
        Func<BrepVertexId, BrepEdgeId, BrepEdgeId, Func<IEnumerable<BrepEdgeId>>, SweepGlueResult> glue,
        CancellationToken cancellationToken)
    {
        foreach (var vertex in vertices)
        {
            var bound = (long)readEdgeCount() + 2;
            for (long pass = 0; ; pass++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (pass >= bound)
                    throw new InvalidOperationException("The edge glue rescan exceeded its source bound.");

                var edges = readIncidentEdges(vertex);
                var removed = new bool[edges.Length];
                var glued = false;
                for (var first = 0; first < edges.Length; first++)
                {
                    if (removed[first])
                        continue;
                    for (var second = first + 1; second < edges.Length; second++)
                    {
                        if (removed[second])
                            continue;
                        switch (glue(vertex, edges[first], edges[second], ReadRemaining))
                        {
                            case SweepGlueResult.KeptSecond:
                                edges[first] = edges[second];
                                removed[first] = false;
                                goto case SweepGlueResult.KeptFirst;
                            case SweepGlueResult.KeptFirst:
                                removed[second] = true;
                                glued = true;
                                break;
                            case SweepGlueResult.FirstRemoved:
                                removed[first] = true;
                                break;
                            case SweepGlueResult.SecondRemoved:
                                removed[second] = true;
                                break;
                        }
                    }
                }
                if (!glued)
                    break;

                IEnumerable<BrepEdgeId> ReadRemaining() => edges.Where((_, index) => !removed[index]);
            }
        }
    }
}
