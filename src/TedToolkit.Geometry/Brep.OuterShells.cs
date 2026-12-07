// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/brep/outer_shells.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Finds the exterior boundary shell of each bounded region reachable from the unbounded region.</summary>
    /// <returns>A map from each reached bounded region to its shell facing the region that encloses it.</returns>
    /// <remarks>The breadth-first walk crosses opposite face sides in stored shell and face use order.
    /// It depends only on topology. An open sheet can face itself and introduces no additional region.</remarks>
    public ImmutableDictionary<BrepRegionId, BrepShellId> GetOuterShells()
    {
        var exterior = Array.FindIndex(_regions, region => region.IsExterior);
        if (exterior < 0)
            return ImmutableDictionary<BrepRegionId, BrepShellId>.Empty;

        var outer = ImmutableDictionary.CreateBuilder<BrepRegionId, BrepShellId>();
        var sideShells = ReadFaceSideShells();
        var reached = new Queue<BrepRegionId>();
        var root = new BrepRegionId(exterior);
        reached.Enqueue(root);
        while (reached.TryDequeue(out var region))
            foreach (var shell in GetRegion(region).Shells)
                foreach (var mate in ReadMatedShells(shell, sideShells))
                {
                    var beyond = GetShell(mate).Region;
                    if (beyond != root && outer.TryAdd(beyond, mate))
                        reached.Enqueue(beyond);
                }
        return outer.ToImmutable();
    }
}
