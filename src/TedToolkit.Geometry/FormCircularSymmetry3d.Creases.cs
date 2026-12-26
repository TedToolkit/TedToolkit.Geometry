// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype.rs::topology and feature-forms/src/lib.rs::Cage::with_creases.

namespace TedToolkit.Geometry;

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Expands a crease or removal selection to all rotated copies on a quad cage.</summary>
    /// <param name="cage">The cage bound to this correspondence.</param>
    /// <param name="edges">Picked control pairs, in either orientation. Repeated picks are allowed.</param>
    /// <param name="vertices">Picked controls to crease independently of the edges.</param>
    /// <param name="sharpness">The sharpness to apply, from zero for removal through ten for a permanent crease.</param>
    /// <param name="expandedEdges">Distinct pairs in lexicographic order with the lower control first, empty on refusal.</param>
    /// <param name="expandedVertices">Distinct control indices in ascending order, empty on refusal.</param>
    /// <returns>True for a nonempty, valid edit on this cage.</returns>
    /// <remarks>A positive value requires actual cage edges. Removing a crease on a pair of valid
    /// controls that carries none is a no-op. The caller owns the crease values on unselected elements.</remarks>
    public bool TryExpandCreaseSelection(FormControlCage3d cage, ReadOnlySpan<CageEdge> edges,
        ReadOnlySpan<int> vertices, double sharpness, out CageEdge[] expandedEdges, out int[] expandedVertices)
    {
        ArgumentNullException.ThrowIfNull(cage);
        expandedEdges = [];
        expandedVertices = [];
        if (edges.IsEmpty && vertices.IsEmpty || sharpness is not (>= 0 and <= 10) ||
            cage.Faces.Length != _faceImages.Length ||
            !TryCreate(cage, Point, Direction, Sectors, _partners, out var bound) ||
            !bound._faceImages.AsSpan().SequenceEqual(_faceImages))
            return false;

        // Each existing key already brought the rest of its orbit. This
        // also handles reversed picks and a fixed control on the axis.
        var copies = new SortedSet<(int Start, int End)>();
        foreach (var (start, end) in edges)
        {
            if ((uint)start >= (uint)_partners.Length || (uint)end >= (uint)_partners.Length)
                return false;
            var edge = new CageEdge(start, end);
            while (copies.Add(edge.Key))
                edge = new(_partners[edge.Start], _partners[edge.End]);
        }

        var controls = new SortedSet<int>();
        foreach (var vertex in vertices)
        {
            if ((uint)vertex >= (uint)_partners.Length)
                return false;
            var id = vertex;
            while (controls.Add(id))
                id = _partners[id];
        }

        // The native erase removes matching keys before validating the
        // remaining creases. Only an insertion has to prove adjacency.
        if (sharpness > 0 && copies.Count != 0)
        {
            var available = new HashSet<(int Start, int End)>();
            foreach (var face in cage.Faces)
                for (var i = 0; i < 4; i++)
                    available.Add(new CageEdge(face[i], face[(i + 1) % 4]).Key);
            if (!available.IsSupersetOf(copies))
                return false;
        }
        expandedEdges = copies.Select(edge => new CageEdge(edge.Start, edge.End)).ToArray();
        expandedVertices = controls.ToArray();
        return true;
    }
}
