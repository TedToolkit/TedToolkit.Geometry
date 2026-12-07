// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts face boundary traversal and lamina queries from topology/face/p3.rs and p4.rs,
// topology/topology_traverser.rs, and topology/edgeuse/p1.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Lists the edges of a face in boundary loop order.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="outerLoopOnly">Whether to restrict the result to the first boundary loop.</param>
    /// <returns>Edge IDs in the direction of the face's primary side, with duplicates suppressed within each loop.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    public BrepEdgeId[] GetFaceEdgeIds(BrepFaceId face, bool outerLoopOnly = false)
    {
        if ((uint)face.Index >= (uint)_faces.Length)
            throw new ArgumentOutOfRangeException(nameof(face));
        var entity = GetFace(face);
        var loops = entity.Loops;
        if (outerLoopOnly && !loops.IsEmpty)
            loops = loops[..1];
        var result = new List<BrepEdgeId>();
        var seen = new HashSet<BrepEdgeId>();
        foreach (var loop in loops)
        {
            var edges = GetLoop(loop).Edges;
            seen.Clear();
            for (var i = 0; i < edges.Length; i++)
            {
                var index = entity.FirstSideIsReversed ? edges.Length - 1 - i : i;
                if (seen.Add(edges[index].Edge))
                    result.Add(edges[index].Edge);
            }
        }
        return result.ToArray();
    }

    /// <summary>Determines whether an edge occurs once in the face loops of the body.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the snapshot.</exception>
    public bool IsLaminaEdge(BrepEdgeId edge) => GetRadialEdgeUses(edge).Length == 1;

    /// <summary>Determines whether two or more uses of an edge belong to the same face.</summary>
    /// <param name="face">The face ID in this snapshot.</param>
    /// <param name="edge">The edge ID in this snapshot.</param>
    /// <returns>Whether the face uses the edge at least twice, as it does along a shared seam.</returns>
    /// <exception cref="ArgumentOutOfRangeException">Either topology ID is outside the snapshot.</exception>
    public bool IsFaceOnBothSidesOfEdge(BrepFaceId face, BrepEdgeId edge)
    {
        RequireFaceForQuery(face);
        var seen = false;
        foreach (var use in GetRadialEdgeUses(edge))
        {
            if (use.Face != face)
                continue;
            if (seen)
                return true;
            seen = true;
        }
        return false;
    }

    /// <summary>Determines whether all boundary edges of the face are lamina edges.</summary>
    /// <remarks>This returns true for a face without boundary edges.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    public bool IsLaminaFace(BrepFaceId face) => GetFaceEdgeIds(face).All(IsLaminaEdge);

    /// <summary>Determines whether the face has any lamina edge on its boundary loops.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    public bool HasLaminaEdge(BrepFaceId face) => GetFaceEdgeIds(face).Any(IsLaminaEdge);

    /// <summary>Determines whether two consecutive outer boundary edges are lamina edges.</summary>
    /// <remarks>The last edge is followed by the first, including when the loop has a single edge.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The face ID is outside the snapshot.</exception>
    public bool HasConsecutiveLaminaEdges(BrepFaceId face)
    {
        var edges = GetFaceEdgeIds(face, outerLoopOnly: true);
        if (edges.Length == 0)
            return false;
        var previous = IsLaminaEdge(edges[^1]);
        foreach (var edge in edges)
        {
            var current = IsLaminaEdge(edge);
            if (previous && current)
                return true;
            previous = current;
        }
        return false;
    }
}
