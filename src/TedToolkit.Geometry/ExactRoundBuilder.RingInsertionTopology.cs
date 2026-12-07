// Adapts the insertion and local stitch in SolidCore's blend/fillet_executive/session/insertion. See NOTICE.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public static partial class ExactRoundBuilder
{
    private static bool TryAssembleRingInsertion(Brep body, RingRail oldFirst, RingRail oldSecond,
        RingSideEdit first, RingSideEdit second, Brep sheet, [NotNullWhen(true)] out Brep? rounded)
    {
        rounded = null;
        var sourceEdge = oldFirst.Use.Edge;
        var sourceVertex = oldFirst.Vertex;
        var round = new BrepFaceId(body.Faces.Length);
        var shells = body.Shells.ToArray();
        bool? materialSide = null;
        var occurrences = 0;
        var firstRoundSide = false;
        for (var i = 0; i < shells.Length; i++)
        {
            var shell = shells[i];
            BrepFaceUse? a = null;
            BrepFaceUse? b = null;
            foreach (var side in shell.Faces)
            {
                if (side.Face == oldFirst.Face)
                {
                    if (a.HasValue)
                        return false;
                    a = side;
                }
                if (side.Face == oldSecond.Face)
                {
                    if (b.HasValue)
                        return false;
                    b = side;
                }
            }
            if (!a.HasValue && !b.HasValue)
                continue;
            if (a is not { } firstUse || b is not { } secondUse)
                return false;
            // Both rails must traverse in opposite directions on adjacent faces.
            var reversed = !(firstUse.IsReversed ^ oldFirst.Use.IsReversed);
            if ((secondUse.IsReversed ^ oldSecond.Use.IsReversed) != reversed ||
                (occurrences > 0 && reversed == firstRoundSide))
                return false;
            if (occurrences++ == 0)
                firstRoundSide = reversed;
            if (!body.GetRegion(shell.Region).IsVoid)
            {
                if (materialSide.HasValue)
                    return false;
                materialSide = reversed;
            }
            shells[i] = new(shell.Region, [.. shell.Faces, new BrepFaceUse(round, reversed)],
                shell.WireEdges.ToArray(), shell.Vertex);
        }
        if (occurrences != 2 || materialSide is not { } orientation)
            return false;

        var secondVertex = new BrepVertexId(body.Vertices.Length);
        var vertices = new BrepVertex[body.Vertices.Length + 1];
        body.Vertices.CopyTo(vertices);
        vertices[sourceVertex.Index] = sheet.Vertices[0];
        vertices[secondVertex.Index] = sheet.Vertices[1];

        var secondRail = new BrepEdgeId(body.Edges.Length);
        var roundSeam = new BrepEdgeId(body.Edges.Length + 1);
        var edges = new BrepEdge[body.Edges.Length + 2];
        body.Edges.CopyTo(edges);
        edges[sourceEdge.Index] = RemapSheetEdge(sheet.Edges[0]);
        edges[secondRail.Index] = RemapSheetEdge(sheet.Edges[1]);
        edges[roundSeam.Index] = RemapSheetEdge(sheet.Edges[2]);
        if (first.Seam is { } aSeam)
            edges[aSeam.Index] = first.ContinuedSeam;
        if (second.Seam is { } bSeam)
            edges[bSeam.Index] = second.ContinuedSeam with
            {
                StartVertex = ReplaceOldVertex(second.ContinuedSeam.StartVertex),
                EndVertex = ReplaceOldVertex(second.ContinuedSeam.EndVertex),
            };

        var roundLoop = new BrepLoopId(body.Loops.Length);
        var loops = new BrepLoop[body.Loops.Length + 1];
        body.Loops.CopyTo(loops);
        foreach (var (id, trims) in first.Loops)
            loops[id.Index] = new(trims, body.GetLoop(id).Vertex);
        foreach (var (id, trims) in second.Loops)
            loops[id.Index] = new(Array.ConvertAll(trims, trim =>
                trim.Edge == sourceEdge ? trim with { Edge = secondRail } : trim), body.GetLoop(id).Vertex);
        BrepEdgeId[] sheetEdges = [sourceEdge, secondRail, roundSeam];
        var boundary = sheet.GetLoop(sheet.Faces[0].Loops[0]).Edges.ToArray();
        loops[roundLoop.Index] = new(Array.ConvertAll(boundary, use => use with { Edge = sheetEdges[use.Edge.Index] }));
        var faces = new BrepFace[body.Faces.Length + 1];
        body.Faces.CopyTo(faces);
        faces[oldFirst.Face.Index] = first.Face;
        faces[oldSecond.Face.Index] = second.Face;
        var inserted = sheet.Faces[0];
        faces[round.Index] = inserted.WithLoops([roundLoop], orientation);
        var result = new Brep(vertices, edges, loops, faces, shells, body.Regions.ToArray(), tolerance: body.Tolerance);
        if (!result.IsManifoldSolid)
            return false;
        rounded = result;
        return true;

        BrepVertexId? ReplaceOldVertex(BrepVertexId? vertex) => vertex == sourceVertex ? secondVertex : vertex;
        BrepEdge RemapSheetEdge(BrepEdge edge) => edge with
        {
            StartVertex = edge.StartVertex?.Index == 0 ? sourceVertex : secondVertex,
            EndVertex = edge.EndVertex?.Index == 0 ? sourceVertex : secondVertex,
        };
    }
}
