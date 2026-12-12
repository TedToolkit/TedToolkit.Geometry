// Adapts merge_twin_edges in SolidCore's solidcore-step/src/assembly.rs. See NOTICE.

using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Convert.Step;

public sealed partial class StepGeometryReader
{
    private void MergeTwinEdges(StepFaceTopology topology, IEnumerable<StepFaceBounds> faces)
    {
        var bounds = faces.ToArray();
        var loops = bounds.SelectMany(face => face.Edges).ToArray();
        var counts = new int[topology.Edges.Count];
        var sources = new ulong?[counts.Length];
        foreach (var loop in loops)
        foreach (var use in loop)
        {
            counts[use.Edge]++;
            sources[use.Edge] = use.SourceEdge;
        }

        var candidates = Enumerable.Range(0, counts.Length)
            .Where(i => counts[i] == 1 && topology.Edges[i].StartVertex != topology.Edges[i].EndVertex)
            .GroupBy(i => VertexPair(topology.Edges[i]));
        var twins = new Dictionary<int, (int Edge, bool Reverse)>();
        foreach (var pair in candidates)
        {
            if (pair.Take(3).ToArray() is not [var first, var last] ||
                sources[first] is not { } a || sources[last] is not { } b ||
                !EdgesMatch(ReadEdge(a), ReadEdge(b), topology.Edges[first], topology.Edges[last]))
                continue;
            twins.Add(last, (first, topology.Edges[first].StartVertex != topology.Edges[last].StartVertex));
        }
        var orphans = counts.Contains(0);
        if (twins.Count != 0 || orphans)
            topology.CompactEdges(loops, counts, twins);
        if (orphans)
            topology.CompactVertices(bounds.SelectMany(face => face.Vertices));
    }

    private static (int Min, int Max) VertexPair(EdgeRecord edge)
    {
        var a = edge.StartVertex!.Value;
        var b = edge.EndVertex!.Value;
        return (Math.Min(a, b), Math.Max(a, b));
    }

    private static bool EdgesMatch(StepEdgeCurve first, StepEdgeCurve last, EdgeRecord a, EdgeRecord b)
    {
        if (first.LineForm.HasValue || last.LineForm.HasValue)
            return first.LineForm == last.LineForm;
        if (first.Interval != last.Interval)
            return false;

        var curve = a.CurveLabel ?? a.Curve;
        var other = b.CurveLabel ?? b.Curve;
        return (curve, other) switch
        {
            (SplineCurveRecord x, SplineCurveRecord y) => x.Degree == y.Degree &&
                x.Controls.AsSpan().SequenceEqual(y.Controls.AsSpan()) &&
                x.Knots.AsSpan().SequenceEqual(y.Knots.AsSpan()) &&
                x.Weights.AsSpan().SequenceEqual(y.Weights.AsSpan()),
            _ => curve == other,
        };
    }

    private sealed partial class StepFaceTopology
    {
        internal void CompactEdges(FaceBoundaryUse[][] loops, int[] counts, Dictionary<int, (int Edge, bool Reverse)> twins)
        {
            var indices = new int[Edges.Count];
            Array.Fill(indices, -1);
            var next = 0;
            for (var i = 0; i < indices.Length; i++)
            {
                if (counts[i] == 0)
                    continue;
                var retained = twins.TryGetValue(i, out var twin) ? twin.Edge : i;
                // The first occurrence gives the output slot. The retained curve can come from either side.
                if (indices[retained] < 0)
                {
                    indices[retained] = next;
                    Edges[next] = Edges[retained];
                    Modeled[next] = Modeled[retained];
                    next++;
                }
                indices[i] = indices[retained];
            }
            Edges.RemoveRange(next, Edges.Count - next);
            Modeled.RemoveRange(next, Modeled.Count - next);
            RemapIndices(_edgeIndices, indices);
            RemapIndices(_polygonEdges, indices);

            foreach (var loop in loops)
            {
                for (var i = 0; i < loop.Length; i++)
                {
                    var use = loop[i];
                    var reverse = twins.TryGetValue(use.Edge, out var kept) && kept.Reverse;
                    // The STEP edge ID still supplies this occurrence's authored pcurve.
                    loop[i] = use with { Edge = indices[use.Edge], IsReversed = use.IsReversed ^ reverse };
                }
            }
        }

        internal void CompactVertices(IEnumerable<StepVertex> pointBounds)
        {
            var used = new bool[_vertices.Count];
            foreach (var edge in Edges)
            {
                used[edge.StartVertex!.Value] = true;
                used[edge.EndVertex!.Value] = true;
            }
            foreach (var bound in pointBounds)
                if (_vertexIndices.TryGetValue(bound.Id, out var index))
                    used[index] = true;

            var indices = new int[used.Length];
            var next = 0;
            for (var i = 0; i < used.Length; i++)
            {
                indices[i] = used[i] ? next : -1;
                if (used[i])
                    _vertices[next++] = _vertices[i];
            }
            if (next == _vertices.Count)
                return;
            _vertices.RemoveRange(next, _vertices.Count - next);
            RemapIndices(_vertexIndices, indices);
            for (var i = 0; i < Edges.Count; i++)
            {
                var edge = Edges[i];
                Edges[i] = edge with { StartVertex = indices[edge.StartVertex!.Value], EndVertex = indices[edge.EndVertex!.Value] };
            }
        }

        private static void RemapIndices<TKey>(Dictionary<TKey, int> table, int[] indices) where TKey : notnull
        {
            foreach (var key in table.Keys.ToArray())
            {
                var index = indices[table[key]];
                if (index < 0)
                    table.Remove(key);
                else
                    table[key] = index;
            }
        }
    }
}
