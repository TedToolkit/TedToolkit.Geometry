// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the local stitch following face deletion in topology/brep/p5.rs::squeeze_face_in.

namespace TedToolkit.Geometry;

public static partial class BrepStitcher
{
    internal static (Brep Body, BrepVertexId[] DeletedVertices, BrepEdgeId[] DeletedEdges, BrepEdgeId[] NewEdges,
        BrepVertexId[] BoundaryVertices, BrepEdgeId[] BoundaryEdges)
        SqueezeReleasedBoundary(Brep body, HashSet<BrepVertexId> vertices, HashSet<BrepEdgeId> edges,
            double tolerance, CancellationToken cancellationToken) =>
        new StitchState(body, solid: false, wellFormed: false, advanced: new(ManifoldOnly: false), fastEdgeCompare: true)
            .RunSqueeze(vertices, edges, tolerance, cancellationToken);

    private sealed partial class StitchState
    {
        public (Brep Body, BrepVertexId[] DeletedVertices, BrepEdgeId[] DeletedEdges, BrepEdgeId[] NewEdges,
            BrepVertexId[] BoundaryVertices, BrepEdgeId[] BoundaryEdges)
            RunSqueeze(HashSet<BrepVertexId> selectedVertices, HashSet<BrepEdgeId> selectedEdges, double tolerance,
                CancellationToken cancellationToken)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var vertices = selectedVertices.Select(Root).Distinct().OrderBy(SqueezeOrder).ThenBy(id => id.Index).ToArray();
            var consumed = new bool[vertices.Length];
            for (var i = 0; i < vertices.Length; i++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var a = vertices[i];
                if (consumed[i] || Root(a) != a)
                    continue;
                for (var j = i + 1; j < vertices.Length; j++)
                {
                    var b = vertices[j];
                    var reach = Math.Max(tolerance, _source.GetVertex(a).Tolerance + _source.GetVertex(b).Tolerance);
                    var gap = Position(b).OffsetFrom(Position(a)).Length;
                    if (Root(b) == b && gap < reach)
                    {
                        var survivor = StitchCoincidentVertices(a, b, gap, squeezeSmallEdges: true, preferHigherDegree: true);
                        if (survivor != a)
                        {
                            a = survivor;
                            consumed[j] = true;
                        }
                    }
                }
            }
            var survivors = selectedVertices.Select(Root).ToHashSet();
            SplitBoundaryEdges(tolerance, survivors, selectedEdges);
            GlueBoundaryEdges(tolerance, survivors);
            cancellationToken.ThrowIfCancellationRequested();
            if (!_edited)
                return (_source, [], [], [], selectedVertices.ToArray(), selectedEdges.ToArray());

            var body = BuildBody(true, out var edgeMap, out var vertexMap);
            var joinedVertices = Enumerable.Range(0, vertexMap.Length).Where(i => Root(new(i)).Index != i)
                .Select(i => vertexMap[i]).ToHashSet();
            body = MergeAdvancedShellContacts(body, joinedVertices, preserveRadialUses: true).ReanchorAuthoredRadialUses(cancellationToken);
            var deletedVertices = Enumerable.Range(0, _source.Vertices.Length).Select(i => new BrepVertexId(i))
                .Where(id => Root(id) != id).ToArray();
            var deletedEdges = Enumerable.Range(0, _source.Edges.Length).Select(i => new BrepEdgeId(i))
                .Where(IsRemoved).ToArray();
            var newEdges = Enumerable.Range(_source.Edges.Length, _edges.Count - _source.Edges.Length)
                .Where(i => !IsRemoved(new(i))).Select(i => edgeMap[i]).ToArray();
            var boundaryVertices = selectedVertices.Where(id => Root(id) == id).Select(id => vertexMap[id.Index]).ToArray();
            var boundaryEdges = selectedEdges.Where(id => !IsRemoved(id)).Select(id => edgeMap[id.Index]).Concat(newEdges).ToArray();
            return (body, deletedVertices, deletedEdges, newEdges, boundaryVertices, boundaryEdges);
        }

        private BrepVertexId StitchCoincidentVertices(BrepVertexId first, BrepVertexId second, double gap, bool squeezeSmallEdges,
            bool preferHigherDegree = false)
        {
            var shouldGlue = true;
            BrepEdgeId? squeeze = null;
            var limit = 2 * gap;
            var firstDegree = 0;
            var secondDegree = 0;
            for (var i = 0; i < _edges.Count; i++)
            {
                var id = new BrepEdgeId(i);
                if (IsRemoved(id) || _edgeFaces[i].Count == 0 && !_wires.Contains(id) ||
                    Endpoints(_edges[i]) is not { } ends)
                    continue;
                if (ends.A == first || ends.B == first)
                    firstDegree++;
                if (ends.A == second || ends.B == second)
                    secondDegree++;
                if ((ends != (first, second) && ends != (second, first)) || !(SampleLength(_edges[i], limit, segments: 10) < limit))
                    continue;
                if (squeeze.HasValue)
                    return first;
                shouldGlue = false;
                if (_edgeFaces[i].Count <= 1)
                    squeeze = id;
            }
            // Within ten body tolerances SolidCore's default stitch callback keeps the greater edge degree.
            var keepSecond = preferHigherDegree && gap <= 10 * _source.Tolerance && secondDegree > firstDegree;
            var (kept, removed) = keepSecond ? (second, first) : (first, second);
            if (squeezeSmallEdges && squeeze is { } squeezed)
                SqueezeBoundary(squeezed, kept, removed, IncidentLoops(squeezed));
            else if (shouldGlue)
                JoinVertices(kept, removed);
            else
                return first;
            return kept;
        }

        private double SqueezeOrder(BrepVertexId id)
        {
            var point = Position(id);
            return point.X / 6 + point.Y / 3 + point.Z / 2;
        }
    }
}
