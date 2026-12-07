// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts heal/heal_data/p1.rs::fix_infinite_region and topology/brep/p1.rs's region classification.

namespace TedToolkit.Geometry;

public sealed partial class Brep
{
    /// <summary>Repairs the exterior and material labels using the healer's region-count rules.</summary>
    /// <param name="repaired">The repaired snapshot on success, or this snapshot on failure.</param>
    /// <param name="exteriorMarkedSolid">An import reported that the exterior region of a multi-region body was marked solid.
    /// This carries the source flag that the managed exterior representation normalizes to void.</param>
    /// <param name="cancellationToken">Cancels the exterior ray search and region remapping.</param>
    /// <returns>True when the repair succeeded or the existing labels satisfy the applicable rule.</returns>
    /// <remarks>A two-region body always requires a geometric exterior result. A repaired exterior becomes the first
    /// region, preserving the circular order of the region list. Vertex, edge, face and shell IDs stay stable.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryRepairExteriorRegion(out Brep repaired, bool exteriorMarkedSolid = false,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        repaired = this;
        var former = Array.FindIndex(_regions, region => region.IsExterior);
        if (former < 0)
            return false;
        var twoRegions = _regions.Length == 2;
        if (!twoRegions && (_regions.Length == 1 || !exteriorMarkedSolid))
            return true;
        if (InferExteriorRegion(cancellationToken) is not { } exterior)
            return false;

        if (exterior.Index == 0 && former == 0 && (!twoRegions || !_regions[1].IsVoid))
            return true;
        var regions = new BrepRegion[_regions.Length];
        var shells = exterior.Index == 0 ? _shells : (BrepShell[])_shells.Clone();
        for (var i = 0; i < regions.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var oldIndex = (int)(((long)exterior.Index + i) % regions.Length);
            var region = _regions[oldIndex];
            var outside = i == 0;
            var isVoid = outside || !twoRegions && (oldIndex == former || region.IsVoid);
            regions[i] = region.IsExterior == outside && region.IsVoid == isVoid
                ? region
                : new(outside, region.Shells.ToArray(), isVoid);
            if (oldIndex != i)
                foreach (var id in region.Shells)
                {
                    cancellationToken.ThrowIfCancellationRequested();
                    var shell = _shells[id.Index];
                    shells[id.Index] = new(new(i), shell.Faces.ToArray(), shell.WireEdges.ToArray(), shell.Vertex);
                }
        }

        repaired = new Brep(_vertices, _edges, _loops, _faces, shells, regions, _authoredRadialUses, tolerance: Tolerance)
            .ReanchorAuthoredRadialUses(cancellationToken);
        return true;
    }

    /// <summary>Classifies nested regions by alternating void and material across opposite shell sides.</summary>
    /// <param name="classified">The result on success, or this snapshot on failure.</param>
    /// <param name="cancellationToken">Cancels the shell traversal.</param>
    /// <returns>True when the traversal finishes from an exterior region at the head of the body.</returns>
    /// <remarks>Each reached bounded region lists its enclosing shell first. The traversal follows shell and face-use
    /// order. Region and shell IDs stay stable, and regions outside the walk retain their labels and shell lists.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryClassifyNestedRegions(out Brep classified, CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        classified = this;
        if (_regions.Length == 0 || !_regions[0].IsExterior)
            return false;
        var voidFlags = _regions.Select(region => region.IsVoid).ToArray();
        var order = _regions.Select(region => region.Shells.ToArray()).ToArray();
        var sideShells = ReadFaceSideShells();
        var queue = new Queue<BrepShellId>(order[0]);
        var remaining = 4L * _shells.Length + 16;
        while (queue.TryDequeue(out var shell))
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (--remaining < 0 || (uint)shell.Index >= _shells.Length)
                return false;
            var owner = _shells[shell.Index].Region.Index;
            if ((uint)owner >= _regions.Length)
                return false;
            var nestedIsVoid = !voidFlags[owner];
            foreach (var mate in ReadMatedShells(shell, sideShells))
            {
                var nested = _shells[mate.Index].Region.Index;
                if ((uint)nested >= _regions.Length)
                    return false;
                var shells = order[nested];
                var first = Array.IndexOf(shells, mate);
                if (first < 0 || shells.Length - 1L > remaining - queue.Count)
                    return false;
                if (first > 0)
                    order[nested] = shells = [.. shells.AsSpan(first), .. shells.AsSpan(0, first)];
                voidFlags[nested] = nestedIsVoid;
                for (var i = 1; i < shells.Length; i++)
                    queue.Enqueue(shells[i]);
            }
        }

        BrepRegion[]? regions = null;
        for (var i = 0; i < order.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var region = _regions[i];
            var isVoid = region.IsExterior || voidFlags[i];
            if (isVoid == region.IsVoid && region.Shells.SequenceEqual(order[i]))
                continue;
            regions ??= (BrepRegion[])_regions.Clone();
            regions[i] = new(region.IsExterior, order[i], isVoid);
        }
        if (regions is not null)
            classified = new Brep(_vertices, _edges, _loops, _faces, _shells, regions, _authoredRadialUses, tolerance: Tolerance)
                .ReanchorAuthoredRadialUses(cancellationToken);
        return true;
    }
}
