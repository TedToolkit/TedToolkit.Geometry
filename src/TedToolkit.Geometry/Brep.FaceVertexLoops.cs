// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts topology/brep/p9.rs::make_vertex_loop for an immutable snapshot.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    internal Brep WithFaceVertexLoops(List<(BrepFaceId Face, BrepVertex Vertex)> sites, CancellationToken cancellationToken)
    {
        if (sites.Count == 0)
            return this;
        var faces = (BrepFace[])_faces.Clone();
        var vertices = new BrepVertex[_vertices.Length + sites.Count];
        var loops = new BrepLoop[_loops.Length + sites.Count];
        _vertices.CopyTo(vertices, 0);
        _loops.CopyTo(loops, 0);
        var additions = new Dictionary<BrepFaceId, List<BrepLoopId>>();
        for (var i = 0; i < sites.Count; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var (face, vertex) = sites[i];
            var id = _vertices.Length + i;
            var loop = _loops.Length + i;
            vertices[id] = vertex;
            loops[loop] = new([], new(id));
            if (!additions.TryGetValue(face, out var owned))
                additions.Add(face, owned = []);
            owned.Add(new(loop));
        }
        foreach (var (face, owned) in additions)
        {
            var current = faces[face.Index];
            faces[face.Index] = current.WithLoops([.. current.Loops, .. owned]);
        }
        return new(vertices, _edges, loops, faces, _shells, _regions, _authoredRadialUses, tolerance: Tolerance);
    }
}
