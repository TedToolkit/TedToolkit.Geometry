// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// Adapts the edge version of test_closure_split_region in SolidCore's topology/brep/p10.rs.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>The repartitioned body and the matching shell and region IDs allocated by the paired-loop search.</summary>
/// <param name="Body">The resulting snapshot. When no topology or labels changed, this is the source snapshot.</param>
/// <param name="NewShells">The new shells in split order.</param>
/// <param name="NewRegions">The owners of the new shells in the resulting snapshot.</param>
public sealed record BrepSpineRegionSplitResult(Brep Body, ImmutableArray<BrepShellId> NewShells,
    ImmutableArray<BrepRegionId> NewRegions);

public sealed partial class Brep
{
    /// <summary>Partitions closed regions found by walking paired face loops at a spine edge.</summary>
    /// <param name="edge">An edge in this snapshot. At least three face-loop occurrences are needed to test for closure.</param>
    /// <param name="findExterior">Whether to reinfer the exterior after processing matching loops.</param>
    /// <param name="cancellationToken">Cancels loop matching, region partitioning and exterior inference.</param>
    /// <returns>The snapshot and the direct splits in radial pair order.</returns>
    /// <remarks>A pair must walk the same clockwise edge IDs from the supplied edge. Each pair is tested
    /// against the snapshot resulting from earlier splits. The resulting exterior has region ID zero.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The edge ID is outside the snapshot.</exception>
    /// <exception cref="InvalidOperationException">Matched loops were found and the requested exterior could not be inferred.</exception>
    /// <exception cref="OperationCanceledException">The operation was canceled.</exception>
    public BrepSpineRegionSplitResult SplitClosedRegionsAtEdge(BrepEdgeId edge, bool findExterior = true,
        CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var radial = GetRadialEdgeUses(edge);
        if (radial.Length < 3)
            return new(this, [], []);

        var cycles = new BrepEdgeId[radial.Length][];
        for (var i = 0; i < cycles.Length; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            cycles[i] = ReadClockwiseSpineCycle(radial[i]);
        }
        var body = this;
        var newShells = ImmutableArray.CreateBuilder<BrepShellId>();
        var matched = false;
        for (var i = 0; i < cycles.Length; i++)
            for (var j = i + 1; j < cycles.Length; j++)
            {
                cancellationToken.ThrowIfCancellationRequested();
                if (!SameClockwiseEdges(cycles[i], cycles[j]))
                    continue;
                matched = true;
                Split(radial[i]);
                Split(radial[j]);
            }

        if (matched && findExterior)
        {
            if (body.InferExteriorRegion(cancellationToken) is not { } exterior)
                throw new InvalidOperationException("No ray through the split body resolved its exterior region.");
            body = body.WithSplitExterior(exterior);
        }
        if (!ReferenceEquals(body, this))
            body = body.PutSplitExteriorFirst(cancellationToken).ReanchorAuthoredRadialUses(cancellationToken);
        return new(body, newShells.ToImmutable(), newShells.Select(shell => body.GetShell(shell).Region).ToImmutableArray());

        void Split(BrepEdgeUseReference use)
        {
            // The native mate-then-radial walk visits the edge occurrences on the side running against the edge.
            if (body.SplitClosedRegionCore(new(use.Face, !use.IsUpper), false, 0, cancellationToken) is not { } result)
                return;
            body = result.Body;
            newShells.Add(result.NewShell);
        }

        static bool SameClockwiseEdges(BrepEdgeId[] first, BrepEdgeId[] second)
        {
            for (var i = 0; i < first.Length; i++)
                if (first[i] != second[i % second.Length])
                    return false;
            return true;
        }
    }

    private BrepEdgeId[] ReadClockwiseSpineCycle(BrepEdgeUseReference use)
    {
        var loop = GetLoop(GetFace(use.Face).Loops[use.LoopIndex]);
        var edges = new List<BrepEdgeId>(loop.TrimCount);
        var position = use.TrimIndex;
        for (var i = 0; i < loop.TrimCount; i++)
        {
            // For the opposite face side clockwise is the increasing trim order.
            position = !use.IsUpper
                ? (position + 1) % loop.TrimCount
                : position == 0 ? loop.TrimCount - 1 : position - 1;
            if (loop.GetTrim(position).Edge is { } edge)
                edges.Add(edge);
        }
        return edges.ToArray();
    }
}
