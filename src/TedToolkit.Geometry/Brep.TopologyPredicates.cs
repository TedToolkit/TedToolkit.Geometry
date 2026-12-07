// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p2.rs, topology/shell.rs, and query/api_queries.rs.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Gets whether every attached edge has four face-side uses and no vertex stands alone.</summary>
    /// <remarks>The query does not require a material region label. Use <see cref="IsManifoldSolid"/>
    /// when the result must also represent a solid region.</remarks>
    public bool IsClosedManifold => CheckClosedIncidence(allowTouchingSolids: false);

    /// <summary>Gets whether the topology can represent solids that meet along edges or at vertices.</summary>
    /// <remarks>The body must have at least two regions. Each edge must have a positive multiple of four
    /// face-side uses, and isolated vertex shells are excluded. This is a topology check.</remarks>
    public bool IsClosedTouchingSolids => _regions.Length >= 2 && CheckClosedIncidence(allowTouchingSolids: true);

    /// <summary>Gets whether a single shell has at least one edge and only lamina or manifold edges.</summary>
    public bool IsSheet => CheckSheet(requireOrientation: false);

    /// <summary>Gets whether the sheet's first face sides agree across its manifold edges.</summary>
    public bool IsOrientedSheet => CheckSheet(requireOrientation: true);

    /// <summary>Gets the shells that own the opposite sides of faces of this shell.</summary>
    /// <param name="shell">The shell in this snapshot.</param>
    /// <returns>Distinct shell IDs in first-seen face-use order. A sheet can mate to itself.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The shell ID is outside this body.</exception>
    public BrepShellId[] GetMatedShells(BrepShellId shell)
    {
        if ((uint)shell.Index >= _shells.Length)
            throw new ArgumentOutOfRangeException(nameof(shell));
        return _shells[shell.Index].Faces.IsEmpty ? [] : ReadMatedShells(shell, ReadFaceSideShells()).ToArray();
    }

    private List<BrepShellId> ReadMatedShells(BrepShellId shell, int[] sideShells)
    {
        if (_shells[shell.Index].Faces.IsEmpty)
            return [];
        var seen = new HashSet<int>();
        var mates = new List<BrepShellId>();
        foreach (var side in _shells[shell.Index].Faces)
        {
            var opposite = sideShells[2 * side.Face.Index + (side.IsReversed ? 0 : 1)];
            if (opposite >= 0 && seen.Add(opposite))
                mates.Add(new(opposite));
        }
        return mates;
    }

    private int[] ReadFaceSideShells()
    {
        var sideShells = new int[2 * _faces.Length];
        Array.Fill(sideShells, -1);
        for (var i = 0; i < _shells.Length; i++)
            foreach (var side in _shells[i].Faces)
                sideShells[2 * side.Face.Index + (side.IsReversed ? 1 : 0)] = i;
        return sideShells;
    }

    /// <summary>Gets whether this shell has a face whose opposite side belongs to a different shell.</summary>
    /// <param name="shell">The shell in this snapshot.</param>
    /// <returns>True when an opposite face side belongs to another shell.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The shell ID is outside this body.</exception>
    public bool IsClosedShell(BrepShellId shell) => GetMatedShells(shell).Any(mate => mate != shell);

    private bool CheckClosedIncidence(bool allowTouchingSolids)
    {
        if (_shells.Any(shell => shell.Vertex.HasValue))
            return false;
        var incidence = new int[_edges.Length];
        foreach (var shell in _shells)
            foreach (var side in shell.Faces)
                foreach (var loop in GetFace(side.Face).Loops)
                    foreach (var use in GetLoop(loop).Edges)
                        incidence[use.Edge.Index]++;
        foreach (var count in incidence)
            if (allowTouchingSolids ? count < 4 || count % 4 != 0 : count != 4)
                return false;
        return ReadAttachedVertices().All(attached => attached);
    }

    private bool CheckSheet(bool requireOrientation)
    {
        if (_shells.Length != 1 || _edges.Length == 0 || !_shells[0].WireEdges.IsEmpty)
            return false;
        foreach (var edgeUses in WalkEdgeUses())
        {
            if (edgeUses is not { Count: 1 or 2 })
                return false;
            if (requireOrientation && edgeUses.Count == 2 &&
                RunsAgainstCurve(edgeUses[0]) == RunsAgainstCurve(edgeUses[1]))
                return false;
        }
        return true;

        bool RunsAgainstCurve(BrepEdgeUseReference use) => use.IsUpper != GetFace(use.Face).FirstSideIsReversed;
    }
}
