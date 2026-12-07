// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/p3.rs::{split_disconnected_shells,regroup_split_region}.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Splits disconnected face shells and regroups their bounded regions by nesting.</summary>
    /// <param name="cancellationToken">Cancels connectivity and containment searches.</param>
    /// <returns>The edited snapshot, or the same snapshot when every face shell is connected.</returns>
    /// <remarks>Connectivity follows shared vertices and attached wires. The component containing the original
    /// first face retains its shell ID. Bounded regions keep a containing shell with its immediate cavities,
    /// and new regions inherit the material flag. Exterior components belong to the original exterior region.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public Brep SplitDisconnectedShells(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var shells = new List<BrepShell>(_shells);
        var regions = new List<BrepRegion>(_regions);
        var boundaries = new BrepVertexId[]?[_faces.Length];
        for (var i = 0; i < _regions.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = _regions[i];
            var members = new List<BrepShellId>(region.Shells.ToArray());
            for (var j = 0; j < members.Count; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                var id = members[j];
                if (TrySeparateShellComponent(shells[id.Index], boundaries, cancellationToken) is not { } split)
                    continue;
                shells[id.Index] = split.First;
                members.Add(new(shells.Count));
                shells.Add(split.Remainder);
            }
            if (members.Count == region.Shells.Length)
                continue;

            regions[i] = new(region.IsExterior, members.ToArray(), region.IsVoid);
            if (!region.IsExterior)
            {
                var partition = new Brep(_vertices, _edges, _loops, _faces, shells.ToArray(), regions.ToArray(),
                    _authoredRadialUses, tolerance: Tolerance);
                partition.RegroupDisconnectedShellRegion(new(i), shells, regions, cancellationToken);
            }
        }
        return shells.Count == _shells.Length ? this :
            new Brep(_vertices, _edges, _loops, _faces, shells.ToArray(), regions.ToArray(), _authoredRadialUses, tolerance: Tolerance)
                .ReanchorAuthoredRadialUses(cancellationToken);
    }

    private (BrepShell First, BrepShell Remainder)? TrySeparateShellComponent(BrepShell shell, BrepVertexId[]?[] boundaries,
        CancellationToken cancellationToken)
    {
        if (shell.Faces.Length < 2)
            return null;
        var seed = shell.Faces[0].Face.Index;
        if ((boundaries[seed] ??= GetFaceBoundary(_faces[seed]).Vertices).Length == 0)
            return null;
        var roots = ReadShellComponentRoots(shell, boundaries, cancellationToken);
        var firstRoot = roots[0];
        var first = new List<BrepFaceUse>();
        var remainder = new List<BrepFaceUse>();
        var moved = new HashSet<int>();
        for (var i = 0; i < shell.Faces.Length; i++)
        {
            if (roots[i] == firstRoot)
                first.Add(shell.Faces[i]);
            else
            {
                remainder.Add(shell.Faces[i]);
                moved.Add(roots[i]);
            }
        }
        if (remainder.Count == 0)
            return null;

        var firstWires = new List<BrepEdgeId>();
        var remainderWires = new List<BrepEdgeId>();
        for (var i = 0; i < shell.WireEdges.Length; i++)
            (moved.Contains(roots[shell.Faces.Length + i]) ? remainderWires : firstWires).Add(shell.WireEdges[i]);
        return (new(shell.Region, first.ToArray(), firstWires.ToArray()),
            new(shell.Region, remainder.ToArray(), remainderWires.ToArray()));
    }

    private void RegroupDisconnectedShellRegion(BrepRegionId id, List<BrepShell> shells, List<BrepRegion> regions,
        CancellationToken cancellationToken)
    {
        var region = GetRegion(id);
        var members = region.Shells;
        var search = new ShellContainmentSearch(this, cancellationToken);
        var outer = Enumerable.Range(0, members.Length).ToArray();
        var cavity = new bool[members.Length];
        for (var i = 0; i < members.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var shell = GetShell(members[i]);
            try
            {
                cavity[i] = search.HasClosedBoundary(shell) && GetShellVolumeSign(shell.Faces) > 0;
            }
            catch (Exception error) when (error is ArithmeticException or NotSupportedException)
            {
                // An unresolved shell remains the boundary of its own group.
            }
        }
        for (var i = 0; i < members.Length; i++)
        {
            if (!cavity[i] || !search.TryFindContainer(members[i], out var container) || container is not { } parent)
                continue;
            var index = members.IndexOf(parent);
            if (index >= 0 && index != i && !cavity[index] && search.HasClosedBoundary(GetShell(parent)))
                outer[i] = index;
        }

        var keep = outer[0];
        for (var i = 0; i < members.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (outer[i] != i)
                continue;
            var grouped = new List<BrepShellId> { members[i] };
            for (var j = 0; j < members.Length; j++)
                if (j != i && outer[j] == i)
                    grouped.Add(members[j]);
            var replacement = new BrepRegion(false, grouped.ToArray(), region.IsVoid);
            if (i == keep)
                regions[id.Index] = replacement;
            else
            {
                var owner = new BrepRegionId(regions.Count);
                regions.Add(replacement);
                foreach (var shellId in grouped)
                {
                    var shell = shells[shellId.Index];
                    shells[shellId.Index] = new(owner, shell.Faces.ToArray(), shell.WireEdges.ToArray(), shell.Vertex);
                }
            }
        }
    }
}
