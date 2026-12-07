// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-cadir/src/lib.rs::twin_edges and solidcore-step/src/assembly.rs::merge_twin_edges.

using TedToolkit.Geometry.Record;
using static TedToolkit.Geometry.Record.CadIr.CadIrGeometryModel;

namespace TedToolkit.Geometry.Convert.CadIr;

public static partial class CadIrGeometryReader
{
    private sealed partial class RegionAssembly
    {
        private HashSet<string> MergeTwinEdges(IEnumerable<ShellRecord> shells)
        {
            var singlyUsed = new Dictionary<int, string>();
            foreach (var (id, (collapsed, uses)) in _radialUses)
                if (!collapsed && uses.Count == 1 && _edgeIds[id].Edge is int index)
                    singlyUsed.Add(index, id);
            var merged = new HashSet<string>(StringComparer.Ordinal);
            if (singlyUsed.Count < 2)
                return merged;

            var excludedVertices = new HashSet<int>();
            foreach (var id in _collapsedEdges)
            {
                var edge = model.Find("edges", id);
                Protect(ReadText(edge, "start"));
                Protect(ReadText(edge, "end"));
            }
            var redirects = new Dictionary<int, int>();
            foreach (var shell in shells)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var candidates = shell.Faces.SelectMany(use => _faces[use.Face].Loops)
                    .SelectMany(loop => _loops[loop].Trims)
                    .Where(trim => trim.Edge is int edge && singlyUsed.ContainsKey(edge))
                    .Select(trim => trim.Edge!.Value)
                    .Where(Weldable)
                    .GroupBy(Vertices);
                foreach (var group in candidates)
                {
                    if (group.Take(3).Order().ToArray() is not [var first, var second])
                        continue;
                    var a = _edges[first];
                    var b = _edges[second];
                    if (a.StartVertex != b.StartVertex || a.EndVertex != b.EndVertex ||
                        a.Start != b.Start || a.End != b.End || !SameCarrier(a.Curve, b.Curve))
                        continue;
                    var firstId = singlyUsed[first];
                    var secondId = singlyUsed[second];
                    if (!HasOwnRing(firstId) || !HasOwnRing(secondId))
                        continue;
                    redirects.Add(second, first);
                    merged.Add(firstId);
                    merged.Add(secondId);
                    _edges[first] = a with { Tolerance = Math.Max(a.Tolerance, b.Tolerance) };
                }
            }
            if (redirects.Count > 0)
                CompactTwins(redirects);
            return merged;

            void Protect(string vertex)
            {
                if (_vertexIds.TryGetValue(FindJoinedVertex(vertex), out var index))
                    excludedVertices.Add(index);
            }

            bool Weldable(int index) =>
                _edges[index] is { StartVertex: int start, EndVertex: int end } && start != end &&
                !excludedVertices.Contains(start) && !excludedVertices.Contains(end);

            (int, int) Vertices(int index)
            {
                var edge = _edges[index];
                var a = edge.StartVertex!.Value;
                var b = edge.EndVertex!.Value;
                return (Math.Min(a, b), Math.Max(a, b));
            }

            bool HasOwnRing(string edge)
            {
                var use = _radialUses[edge].Uses[0];
                return use.Id == use.Next;
            }
        }

        private void CompactTwins(Dictionary<int, int> redirects)
        {
            var indices = new int[_edges.Count];
            var next = 0;
            for (var i = 0; i < indices.Length; i++)
            {
                if (redirects.TryGetValue(i, out var retained))
                {
                    indices[i] = indices[retained];
                    continue;
                }
                indices[i] = next;
                _edges[next] = _edges[i];
                _spatial[next] = _spatial[i];
                next++;
            }
            _edges.RemoveRange(next, _edges.Count - next);
            _spatial.RemoveRange(next, _spatial.Count - next);
            for (var i = 0; i < _loops.Count; i++)
            {
                var loop = _loops[i];
                if (!loop.Trims.IsEmpty)
                    _loops[i] = loop with
                    {
                        Trims = [.. loop.Trims.Select(trim => trim.Edge is int edge ? trim with { Edge = indices[edge] } : trim)],
                    };
            }
            foreach (var id in _edgeIds.Keys.ToArray())
                if (_edgeIds[id] is { Edge: int edge } entry)
                    _edgeIds[id] = entry with { Edge = indices[edge] };
        }

        private static bool SameCarrier(CurveRecord first, CurveRecord second) => (first, second) switch
        {
            (SplineCurveRecord a, SplineCurveRecord b) => a.Degree == b.Degree &&
                a.Controls.AsSpan().SequenceEqual(b.Controls.AsSpan()) && a.Knots.AsSpan().SequenceEqual(b.Knots.AsSpan()) &&
                a.Weights.AsSpan().SequenceEqual(b.Weights.AsSpan()),
            (HomogeneousSplineCurveRecord a, HomogeneousSplineCurveRecord b) => a.Degree == b.Degree &&
                a.Controls.AsSpan().SequenceEqual(b.Controls.AsSpan()) && a.Knots.AsSpan().SequenceEqual(b.Knots.AsSpan()),
            (PolylineRecord a, PolylineRecord b) => a.Points.AsSpan().SequenceEqual(b.Points.AsSpan()),
            _ => first == second,
        };
    }
}
