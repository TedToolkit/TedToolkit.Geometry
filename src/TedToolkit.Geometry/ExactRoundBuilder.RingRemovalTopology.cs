namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static Brep AssembleRingRemoval(Brep body, BrepFaceId selected, RingRail first, RingRail second,
        BrepEdgeId? seam, BrepEdge sharp, Point3d point, RingSideEdit[] edits)
    {
        var vertexMap = new BrepVertexId[body.Vertices.Length];
        var vertices = new List<BrepVertex>(body.Vertices.Length - 1);
        for (var i = 0; i < body.Vertices.Length; i++)
        {
            if (i == second.Vertex.Index)
                continue;
            vertexMap[i] = new(vertices.Count);
            var existing = body.Vertices[i];
            vertices.Add(i == first.Vertex.Index ? existing with { Point = point } : existing);
        }
        vertexMap[second.Vertex.Index] = vertexMap[first.Vertex.Index];
        var edgeMap = new BrepEdgeId[body.Edges.Length];
        var edges = new List<BrepEdge>(body.Edges.Length - (seam.HasValue ? 2 : 1)) { RemapEdge(sharp) };
        for (var i = 0; i < body.Edges.Length; i++)
        {
            var id = new BrepEdgeId(i);
            if (id == first.Use.Edge || id == second.Use.Edge || id == seam)
                continue;
            edgeMap[i] = new(edges.Count);
            var edge = edits[0].Seam == id ? edits[0].ContinuedSeam :
                edits[1].Seam == id ? edits[1].ContinuedSeam : body.Edges[i];
            edges.Add(RemapEdge(edge));
        }
        var faceMap = new BrepFaceId[body.Faces.Length];
        var faces = new List<BrepFace>(body.Faces.Length - 1);
        var loops = new List<BrepLoop>(body.Loops.Length - body.GetFace(selected).Loops.Length);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            if (id == selected)
                continue;
            var edit = id == first.Face ? edits[0] : id == second.Face ? edits[1] : null;
            var face = edit?.Face ?? body.GetFace(id);
            var remapped = new BrepLoopId[face.Loops.Length];
            for (var j = 0; j < face.Loops.Length; j++)
            {
                var old = face.Loops[j];
                var loop = body.GetLoop(old);
                var trims = edit?.Loops[old] ?? Enumerable.Range(0, loop.TrimCount).Select(loop.GetTrim).ToArray();
                var mapped = Array.ConvertAll(trims, trim => trim with { Edge = trim.Edge is { } edge ? edgeMap[edge.Index] : null,
                    SingularVertex = Remap(trim.SingularVertex) });
                remapped[j] = new(loops.Count);
                loops.Add(new(mapped, Remap(loop.Vertex)));
            }
            faceMap[i] = new(faces.Count);
            faces.Add(face.WithLoops(remapped));
        }
        var shells = Array.ConvertAll(body.Shells.ToArray(), shell => new BrepShell(shell.Region,
            shell.Faces.ToArray().Where(use => use.Face != selected).Select(use => use with { Face = faceMap[use.Face.Index] }).ToArray(),
            shell.WireEdges.ToArray().Select(edge => edgeMap[edge.Index]).ToArray(), Remap(shell.Vertex)));
        return new(vertices.ToArray(), edges.ToArray(), loops.ToArray(), faces.ToArray(), shells, body.Regions.ToArray(),
            tolerance: body.Tolerance);

        BrepVertexId? Remap(BrepVertexId? source) => source is { } id ? vertexMap[id.Index] : null;

        BrepEdge RemapEdge(BrepEdge edge) => edge with { StartVertex = Remap(edge.StartVertex), EndVertex = Remap(edge.EndVertex) };
    }
}
