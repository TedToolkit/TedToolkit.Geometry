// Adapts drop_hairpin_faces in SolidCore's solidcore-step/src/assembly.rs. See NOTICE.

using static TedToolkit.Geometry.Convert.CoordinateConversion;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private int DropHairpinFaces(StepFaceDefinition[][] shells, StepFaceTopology topology)
    {
        var removed = new HashSet<ulong>();
        var pointEdges = new HashSet<int>();
        foreach (var face in shells.SelectMany(shell => shell))
        {
            if (face.Bounds.Vertices.Count != 0 || face.Bounds.Edges is not [var loop])
                continue;
            var open = loop.Where(use => !IsClosed(use)).Take(3).ToArray();
            if (open is not [var a, var b] || a.Edge == b.Edge ||
                a.SourceEdge is not { } first || b.SourceEdge is not { } last)
                continue;
            var aEdge = topology.Edges[a.Edge];
            var bEdge = topology.Edges[b.Edge];
            if (VertexPair(aEdge) != VertexPair(bEdge) || !EdgesMatch(ReadEdge(first), ReadEdge(last), aEdge, bEdge))
                continue;
            var tolerance = GetFaceTolerance(face.Id);
            var closed = loop.Where(IsClosed).Select(use => use.Edge).ToArray();
            if (closed.Any(edge => !IsPointSizedEdge(edge, topology, tolerance)))
                continue;
            removed.Add(face.Id);
            pointEdges.UnionWith(closed);
        }
        if (removed.Count == 0)
            return 0;

        for (var i = 0; i < shells.Length; i++)
        {
            var retained = new List<StepFaceDefinition>(shells[i].Length);
            foreach (var face in shells[i])
            {
                var bounds = face.Bounds;
                if (removed.Contains(face.Id) || (bounds.Edges.Count > 0 &&
                        bounds.Edges.All(loop => loop.All(use => pointEdges.Contains(use.Edge)))))
                    continue;
                var edges = new List<FaceBoundaryUse[]>(bounds.Edges.Count);
                for (var j = 0; j < bounds.Edges.Count; j++)
                {
                    var loop = bounds.Edges[j];
                    var kept = loop.Where(use => !pointEdges.Contains(use.Edge)).ToArray();
                    // A removed inner point loop disappears. Preserve the outer bound when
                    // other, nonempty edge loops keep a face that refers to that bound.
                    if (kept.Length != 0)
                        edges.Add(kept);
                    else if (j == 0)
                        edges.Add(loop);
                }
                retained.Add(face with { Bounds = bounds with { Edges = edges } });
            }
            shells[i] = [.. retained];
        }

        // The report counts the walls themselves. Their end caps can be removed with them.
        return removed.Count;

        bool IsClosed(FaceBoundaryUse use)
        {
            var edge = topology.Edges[use.Edge];
            return edge.StartVertex == edge.EndVertex;
        }
    }

    private static bool IsPointSizedEdge(int index, StepFaceTopology topology, double tolerance)
    {
        var edge = topology.Modeled[index];
        var vertex = Read(topology.Vertex(topology.Edges[index].StartVertex!.Value).Point);
        const int stations = 32;
        for (var i = 0; i <= stations; i++)
        {
            var t = edge.Interval.Evaluate(i / (double)stations);
            var point = edge.Curve.Evaluate(t, i == stations ? SplineKnotSide.Left : SplineKnotSide.Right);
            if (!(point.OffsetFrom(vertex).Length <= tolerance))
                return false;
        }
        return true;
    }
}
