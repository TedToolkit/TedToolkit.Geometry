// SPDX-License-Identifier: Apache-2.0
// Applies fixed-position facet reduction and closed_boundary from solidcore-tess/src/mesher/mod.rs.

using TedToolkit.Geometry.Record;

using static TedToolkit.Geometry.Tess.PlanarTriangulation;

namespace TedToolkit.Geometry.Tess;

public static partial class BrepTessellator
{
    private sealed partial class Plan
    {
        private List<FixedFacetFace>? _fixedFacetFaces;

        private bool HasDistinctSamplesAtSamePosition(Node[][] sides)
        {
            var firstSample = new Dictionary<Coordinate3, int>();
            foreach (var side in sides)
                foreach (var node in side)
                {
                    var point = _vertices[node.Vertex];
                    if (!firstSample.TryAdd(point, node.Vertex) && firstSample[point] != node.Vertex)
                        return true;
                }
            return false;
        }

        private bool HasCoincidentFixedCorners(int fixedCount, ChartTriangle triangle, int a, int b, int c) =>
            triangle.A < fixedCount && triangle.B < fixedCount && _vertices[a] == _vertices[b] ||
            triangle.B < fixedCount && triangle.C < fixedCount && _vertices[b] == _vertices[c] ||
            triangle.C < fixedCount && triangle.A < fixedCount && _vertices[c] == _vertices[a];

        private (int Face, string Reason)? FinishFixedFacetCoverage()
        {
            if (_fixedFacetFaces is not { Count: > 0 } faces)
                return null;

            var collapsed = new HashSet<int>();
            foreach (var face in faces)
            {
                var welded = false;
                if (_coincident.Count != 0)
                {
                    for (var i = face.FirstTriangle; i < face.EndTriangle; i++)
                    {
                        var triangle = _triangles[i];
                        var a = CoincidentRoot(triangle.A);
                        var b = CoincidentRoot(triangle.B);
                        var c = CoincidentRoot(triangle.C);
                        if (a != b && b != c && c != a)
                            continue;
                        collapsed.Add(i);
                        welded = true;
                    }
                }

                // One incidence check sees both reductions. A positional collapse may otherwise
                // overfill an authored side during an earlier, alias-only check.
                var retained = face.Triangles.Where(t => !HasCoincidentFixedCorners(face.FixedCount, t,
                    face.Vertices[t.A], face.Vertices[t.B], face.Vertices[t.C])).ToArray();
                if (!FollowsReducedBoundary(face.Rings, face.Spans, face.Vertices, retained))
                    return (face.Index, welded
                        ? "the triangulation does not follow its sampled boundary after welding coincident face samples"
                        : "the triangulation does not follow its sampled boundary after reducing coincident fixed samples");
                collapsed.UnionWith(face.CoincidentFixedFacets);
            }

            var write = 0;
            for (var read = 0; read < _triangles.Count; read++)
            {
                if (collapsed.Contains(read))
                    continue;
                _triangles[write] = _triangles[read];
                if (_triangleParameters is { } parameters)
                    parameters[write] = parameters[read];
                write++;
            }
            _triangles.RemoveRange(write, _triangles.Count - write);
            if (_triangleParameters is { } retainedParameters)
                retainedParameters.RemoveRange(write, retainedParameters.Count - write);
            return null;
        }

        private sealed record FixedFacetFace(int Index, int FirstTriangle, int EndTriangle, int[][] Rings, ChartSpan?[][] Spans,
            List<int> Vertices, ChartTriangle[] Triangles, int FixedCount, List<int> CoincidentFixedFacets);
    }
}
