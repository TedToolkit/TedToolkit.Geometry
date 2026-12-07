// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/src/offset.rs::outline_touch. See NOTICE.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Ops;

/// <summary>Identifies how the boundary of a face meets itself.</summary>
public enum BrepOutlineTouchKind
{
    /// <summary>A loop visits the same vertex more than once away from an ordinary seam.</summary>
    RepeatedVertex,
    /// <summary>Two loops use the same vertex.</summary>
    SharedVertex,
    /// <summary>A loop vertex lies on another loop's edge within their combined tolerances.</summary>
    VertexOnEdge,
}

/// <summary>Describes the first outline contact encountered on a B-rep face.</summary>
/// <param name="Face">The affected face.</param>
/// <param name="Loop">The loop that provides the contact vertex.</param>
/// <param name="Vertex">The contact vertex.</param>
/// <param name="Point">The modeled position of the vertex.</param>
/// <param name="Kind">The detected contact.</param>
/// <param name="OtherLoop">The other loop when two boundaries meet.</param>
/// <param name="OtherEdge">The edge the vertex lies on for a geometric edge contact.</param>
public readonly record struct BrepOutlineTouch(BrepFaceId Face, BrepLoopId Loop, BrepVertexId Vertex, Point3d Point,
    BrepOutlineTouchKind Kind, BrepLoopId? OtherLoop = null, BrepEdgeId? OtherEdge = null);

public static partial class BrepOperations
{
    /// <summary>Finds the first self-touch or contact between face outlines in the portable body.</summary>
    /// <param name="record">The portable body with its recorded vertex and edge tolerances.</param>
    /// <returns>The outline contact, or null if the query finds none.</returns>
    public static BrepOutlineTouch? FindOutlineTouch(BrepRecord record) => BrepConverter.ToKernel(record).FindOutlineTouch();

    /// <summary>Finds the first self-touch or contact between face outlines in the snapshot.</summary>
    /// <param name="body">The body with its modeled vertex and edge tolerances.</param>
    /// <returns>The outline contact, or null if the query finds none.</returns>
    /// <remarks>The search visits each face in snapshot order and walks its primary side. Edges whose projection is unavailable are skipped.</remarks>
    /// <exception cref="ArgumentNullException">The body is null.</exception>
    public static BrepOutlineTouch? FindOutlineTouch(this Brep body)
    {
        ArgumentNullException.ThrowIfNull(body);
        for (var i = 0; i < body.Faces.Length; i++)
        {
            var id = new BrepFaceId(i);
            var face = body.GetFace(id);
            var side = new BrepFaceUse(id, face.FirstSideIsReversed);
            var loops = new List<(BrepLoopId Id, List<(BrepVertexId Vertex, BrepEdgeId Edge)> Uses)>();
            foreach (var loopId in face.Loops)
            {
                var loop = body.GetLoop(loopId);
                var uses = new List<(BrepVertexId Vertex, BrepEdgeId Edge)>(loop.Edges.Length);
                var doubledEdges = new HashSet<BrepEdgeId>();
                var seenEdges = new HashSet<BrepEdgeId>();
                for (var j = 0; j < loop.Edges.Length; j++)
                {
                    var use = body.GetLoopEdgeUse(side, loopId, j);
                    var edge = body.GetEdge(use.Edge);
                    if ((use.IsReversed ? edge.EndVertex : edge.StartVertex) is not { } vertex)
                        continue;
                    uses.Add((vertex, use.Edge));
                    if (!seenEdges.Add(use.Edge))
                        doubledEdges.Add(use.Edge);
                }
                var seamEnds = uses.Where(use => doubledEdges.Contains(use.Edge)).Select(use => use.Vertex).ToHashSet();
                var counts = uses.CountBy(use => use.Vertex).ToDictionary();
                foreach (var (vertex, _) in uses)
                    if (counts[vertex] > 1 && !seamEnds.Contains(vertex))
                        return new(id, loopId, vertex, body.GetVertex(vertex).Point, BrepOutlineTouchKind.RepeatedVertex);
                loops.Add((loopId, uses));
            }

            foreach (var (loop, uses) in loops)
                foreach (var (other, otherUses) in loops)
                {
                    if (other == loop)
                        continue;
                    var otherVertices = otherUses.Select(use => use.Vertex).ToHashSet();
                    foreach (var (vertex, _) in uses)
                    {
                        if (otherVertices.Contains(vertex))
                            return new(id, loop, vertex, body.GetVertex(vertex).Point, BrepOutlineTouchKind.SharedVertex, other);
                        foreach (var (_, edge) in otherUses)
                            if (OnEdge(vertex, edge))
                                return new(id, loop, vertex, body.GetVertex(vertex).Point, BrepOutlineTouchKind.VertexOnEdge, other, edge);
                    }
                }
        }
        return null;

        bool OnEdge(BrepVertexId vertex, BrepEdgeId edge)
        {
            try
            {
                return body.IsVertexOnEdge(vertex, edge);
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                return false;
            }
        }
    }
}
