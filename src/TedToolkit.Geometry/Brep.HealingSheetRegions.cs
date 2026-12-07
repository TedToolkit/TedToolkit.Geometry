// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the closed sheet repair in heal/heal_data/p1.rs::fix_bad_sheets.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>One attempt to separate two closed radial components that share a shell.</summary>
/// <param name="Seed">The primary face side used to start the split.</param>
/// <param name="OriginalShell">The shell that owned both sides before the attempt.</param>
/// <param name="NewShell">The newly allocated shell, or null when the split was refused.</param>
/// <param name="NewRegion">The region of the new shell in the final snapshot, or null when the split was refused.</param>
public readonly record struct BrepSheetRegionRepairAttempt(BrepFaceUse Seed, BrepShellId OriginalShell,
    BrepShellId? NewShell = null, BrepRegionId? NewRegion = null);

/// <summary>The resulting body and the attempts to repartition its closed sheet faces.</summary>
/// <param name="Body">The immutable body with successful repairs applied.</param>
/// <param name="Attempts">The attempted region splits in input face order.</param>
public sealed record BrepSheetRegionRepairResult(Brep Body, ImmutableArray<BrepSheetRegionRepairAttempt> Attempts);

public sealed partial class Brep
{
    /// <summary>Separates closed face-side components incorrectly assigned to the same shell.</summary>
    /// <param name="cancellationToken">Cancels radial traversal, shell placement, or publication.</param>
    /// <returns>The repartitioned body and the attempts to split its regions.</returns>
    /// <remarks>Each pair of closed components is considered once. Open sheets and face sides already
    /// in separate shells stay in place. Spatial geometry and face IDs are retained.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public BrepSheetRegionRepairResult RepairClosedSheetRegions(CancellationToken cancellationToken = default)
    {
        cancellationToken.ThrowIfCancellationRequested();
        var owners = ReadFaceSideShells();
        var candidates = Enumerable.Range(0, _faces.Length)
            .Where(index => owners[2 * index] >= 0 && owners[2 * index] == owners[2 * index + 1]).ToArray();
        if (candidates.Length == 0)
            return new(this, []);

        var components = GroupRadialFaceSides(cancellationToken);
        var group = new int[owners.Length];
        for (var i = 0; i < components.Length; i++)
            foreach (var side in components[i])
                group[2 * side.Face.Index + (side.IsReversed ? 1 : 0)] = i;

        var marked = new bool[components.Length];
        var attempts = ImmutableArray.CreateBuilder<BrepSheetRegionRepairAttempt>();
        var body = this;
        foreach (var index in candidates)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var first = 2 * index;
            var up = group[first];
            var down = group[first + 1];
            if (up == down || marked[up] || marked[down] || owners[first] != owners[first + 1] || owners[first] < 0)
                continue;

            var id = new BrepFaceId(index);
            if (body.HasLaminaEdge(id))
                continue;
            var seed = new BrepFaceUse(id, body.GetFace(id).FirstSideIsReversed);
            var attempt = new BrepSheetRegionRepairAttempt(seed, new(owners[first]));
            if (body.SplitClosedRegionCore(seed, findExterior: true, depth: 0, cancellationToken,
                    retainDisconnectedComponents: true) is { } split)
            {
                body = split.Body;
                owners = body.ReadFaceSideShells();
                attempt = attempt with { NewShell = split.NewShell };
            }
            attempts.Add(attempt);
            marked[up] = marked[down] = true;
        }

        if (!ReferenceEquals(body, this))
        {
            body = body.PutSplitExteriorFirst(cancellationToken).ReanchorAuthoredRadialUses(cancellationToken);
            for (var i = 0; i < attempts.Count; i++)
                if (attempts[i].NewShell is { } shell)
                    attempts[i] = attempts[i] with { NewRegion = body.GetShell(shell).Region };
        }
        return new(body, attempts.ToImmutable());
    }

    private HashSet<int> AssignDisconnectedSheetSides(BrepFaceUse[][] groups, int[] groupOf, List<int> pending,
        int selected, bool[] moves, bool innerIsNew, CancellationToken cancellationToken)
    {
        // Repair keeps the two sides of physically separate closed components in the pair of
        // shells made from the input shell. Nested and touching components use the normal split.
        var selectedBounds = Bounds(groups[selected]);
        var bounds = pending.ToDictionary(group => group, group => Bounds(groups[group]));
        var assigned = new HashSet<int>();
        foreach (var group in pending)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var mate = MateGroup(groups[group][0]);
            var box = bounds[group];
            if (mate <= group || !bounds.ContainsKey(mate) || !box.IsDisjointFrom(selectedBounds, Tolerance) ||
                groups[group].Any(side => MateGroup(side) != mate) || groups[mate].Any(side => MateGroup(side) != group) ||
                pending.Any(other => other != group && other != mate && !box.IsDisjointFrom(bounds[other], Tolerance)))
                continue;

            var sign = GetShellVolumeSign(groups[group]);
            if (sign == 0)
                continue;
            moves[group] = (sign < 0) == innerIsNew;
            moves[mate] = !moves[group];
            assigned.Add(group);
            assigned.Add(mate);
        }
        return assigned;

        int MateGroup(BrepFaceUse side) => groupOf[2 * side.Face.Index + (side.IsReversed ? 0 : 1)];

        Bounds3d Bounds(BrepFaceUse[] sides)
        {
            var result = Bounds3d.Empty;
            foreach (var side in sides)
            {
                cancellationToken.ThrowIfCancellationRequested();
                result = result.Union(GetFace(side.Face).Surface.GetControlNetBounds());
            }
            return result;
        }
    }
}
