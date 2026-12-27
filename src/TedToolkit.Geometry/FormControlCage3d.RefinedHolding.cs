// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/forms_prototype/freeze.rs::{freeze_points,check_frozen,kept_frozen},
// doc/src/forms.rs::{frozen_closure,editable_control} and feature-forms/src/hierarchy.rs::evaluate_at_depth.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>Instructions for evaluating an ordinary quad hierarchy from its base cage.</summary>
/// <param name="Splits">Logical face requests in authoring order.</param>
/// <param name="Levels">Edits from level zero through the final depth. Omit for no edits.</param>
/// <param name="DeletedFaces">Active logical slots removed together after all splits.</param>
/// <param name="Creases">Original edge constraints before the first overrides.</param>
/// <param name="CornerSharpness">Optional initial corner sharpness, one value per base control.</param>
public sealed record FormRefinedHistory(ImmutableArray<FormFaceRefinement> Splits = default,
    ImmutableArray<FormCageLevel> Levels = default, ImmutableArray<int> DeletedFaces = default,
    ImmutableArray<SubdivisionCrease> Creases = default, ImmutableArray<double> CornerSharpness = default);

public sealed partial class FormControlCage3d
{
    /// <summary>Freezes or releases the selected visible controls and their symmetry copies.</summary>
    /// <param name="history">Edits and topology of this cage at the selection depth.</param>
    /// <param name="frozen">Current holds. They must already include every copy under the active symmetry.</param>
    /// <param name="freeze">Add the selection when true, release it when false.</param>
    /// <param name="updated">The complete new hold set in ascending evaluator index order, empty on refusal.</param>
    /// <param name="vertices">Visible evaluator controls. Repeated picks are allowed.</param>
    /// <param name="edges">Pairs of control picks. Each contributes its endpoints, including on a long chart edge.</param>
    /// <param name="faces">Live chart IDs. A chart pick includes exposed junctions along all four sides.</param>
    /// <param name="all">Select the visible skin instead of individual picks. Releasing all clears the holds.</param>
    /// <param name="fixedBoundary">Permanently fixed profile controls to omit from the selection.</param>
    /// <param name="mirrorPartners">Caller-bound reciprocal reflection table over the complete evaluator.</param>
    /// <param name="symmetry">Optional circular binding in place of a mirror table.</param>
    /// <param name="cancellationToken">Cancels reconstruction or selection.</param>
    /// <returns>True for a valid pick, including a repeated freeze or release that leaves the set unchanged.</returns>
    /// <remarks>Fixed controls can be picked with editable ones. A selection containing only fixed controls
    /// cannot be frozen. The resulting indices can be passed directly to a refined point fit.</remarks>
    /// <exception cref="OperationCanceledException">The request was cancelled.</exception>
    public bool TrySetRefinedHolds(FormRefinedHistory history, ReadOnlySpan<int> frozen, bool freeze, out int[] updated,
        ReadOnlySpan<int> vertices = default, ReadOnlySpan<CageEdge> edges = default, ReadOnlySpan<int> faces = default,
        bool all = false, ReadOnlySpan<int> fixedBoundary = default, ReadOnlySpan<int> mirrorPartners = default,
        FormCircularSymmetry3d? symmetry = null, CancellationToken cancellationToken = default)
    {
        updated = [];
        cancellationToken.ThrowIfCancellationRequested();
        var picked = !vertices.IsEmpty || !edges.IsEmpty || !faces.IsEmpty;
        if (picked == all || !TryReadHoldLayout(history, out var layout, cancellationToken))
            return false;
        var count = layout.ControlLevels.Length;
        if (vertices.Length > count || edges.Length > 4 * count || faces.Length > layout.Charts.Length ||
            frozen.Length > count || fixedBoundary.Length > count ||
            !TryHoldPartners(layout, mirrorPartners, symmetry, out var partners))
            return false;

        var pinned = new bool[count];
        foreach (var id in fixedBoundary)
        {
            if ((uint)id >= (uint)count)
                return false;
            pinned[id] = true;
        }
        var held = new SortedSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)count || layout.ControlLevels[id] < 0 || pinned[id] || !held.Add(id))
                return false;
        foreach (var id in held)
            if (partners.Length != 0 && !held.Contains(partners[id]))
                return false;

        var chosen = new SortedSet<int>();
        foreach (var id in vertices)
            if (!Pick(id))
                return false;
        foreach (var (start, end) in edges)
            if (!Pick(start) || !Pick(end))
                return false;
        foreach (var id in faces)
        {
            if ((uint)id >= (uint)layout.Charts.Length || layout.Charts[id].Boundary.IsDefaultOrEmpty)
                return false;
            foreach (var index in layout.Charts[id].Boundary)
                if (!Pick(index))
                    return false;
        }
        if (all)
            foreach (var cycle in layout.Skin.Faces)
                foreach (var id in cycle)
                    if (!Pick(id))
                        return false;

        if (freeze && chosen.Count == 0 || !TryCloseHolds(layout, chosen, pinned, partners))
            return false;
        if (freeze)
            held.UnionWith(chosen);
        else if (all)
            held.Clear();
        else
            held.ExceptWith(chosen);
        cancellationToken.ThrowIfCancellationRequested();
        updated = [.. held];
        return true;

        bool Pick(int id)
        {
            if ((uint)id >= (uint)count || layout.ControlLevels[id] < 0)
                return false;
            if (!pinned[id])
                chosen.Add(id);
            return true;
        }
    }

    /// <summary>Checks whether a replacement cage preserves the held controls and carries them onto the edited skin.</summary>
    /// <param name="history">Refinements and authored edits of this cage.</param>
    /// <param name="replacement">Base cage of the proposed edit in the same local coordinates.</param>
    /// <param name="next">Refinements and authored edits after the proposed change.</param>
    /// <param name="frozen">Distinct visible controls held before the edit.</param>
    /// <param name="retained">Sorted replacement indices, closed under the new symmetry. Empty on refusal.</param>
    /// <param name="oldToNew">One destination per old evaluator point, −1 for removal. Omit for stable indexing.</param>
    /// <param name="fixedBoundary">Controls on the replacement's permanently fixed profile boundary.</param>
    /// <param name="mirrorPartners">Complete reciprocal reflection table bound to the replacement evaluator.</param>
    /// <param name="symmetry">Optional replacement circular binding instead of reflection partners.</param>
    /// <param name="cancellationToken">Cancels chart construction or evaluation.</param>
    /// <returns>True if every held control retains an editable counterpart at most 1e−6 mm from its source.</returns>
    /// <remarks>For ordinary refinements and removals, stable indices are compared at the shallower of the
    /// two depths. Supply a remapping when the edit renumbers points. This compares final control positions
    /// on both sides even when the mapping is an identity. Both visibility checks use the complete histories.
    /// Only the incoming holds must retain their positions. Newly added copies are held from this edit onward.</remarks>
    /// <exception cref="OperationCanceledException">The request was cancelled.</exception>
    public bool TryTransferRefinedHolds(FormRefinedHistory history, FormControlCage3d replacement, FormRefinedHistory next,
        ReadOnlySpan<int> frozen, out int[] retained, ReadOnlySpan<int> oldToNew = default,
        ReadOnlySpan<int> fixedBoundary = default, ReadOnlySpan<int> mirrorPartners = default,
        FormCircularSymmetry3d? symmetry = null, CancellationToken cancellationToken = default)
    {
        retained = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (replacement is null || !TryReadHoldLayout(history, out var source, cancellationToken) ||
            !replacement.TryReadHoldLayout(next, out var destination, cancellationToken) ||
            frozen.Length > source.ControlLevels.Length || fixedBoundary.Length > destination.ControlLevels.Length ||
            !TryHoldPartners(destination, mirrorPartners, symmetry, out var partners))
            return false;

        var before = source.Evaluator;
        var after = destination.Evaluator;
        if (oldToNew.IsEmpty)
        {
            // A lifted control can sit well below its authored height in a
            // deeper evaluator. Compare on the same subdivision mask.
            var depth = Math.Min(source.Levels.Length, destination.Levels.Length) - 1;
            if (source.Levels.Length > depth + 1 && !TryReadHoldDepth(history, depth, out before, cancellationToken) ||
                destination.Levels.Length > depth + 1 &&
                !replacement.TryReadHoldDepth(next, depth, out after, cancellationToken))
                return false;
        }
        else
        {
            if (oldToNew.Length != before.Controls.Length)
                return false;
            foreach (var id in oldToNew)
                if (id < -1 || id >= after.Controls.Length)
                    return false;
        }

        var pinned = new bool[destination.ControlLevels.Length];
        foreach (var id in fixedBoundary)
        {
            if ((uint)id >= (uint)pinned.Length)
                return false;
            pinned[id] = true;
        }
        var retainedIds = new SortedSet<int>();
        var seen = new HashSet<int>();
        foreach (var id in frozen)
        {
            if ((uint)id >= (uint)before.Controls.Length || source.ControlLevels[id] < 0 || !seen.Add(id))
                return false;
            var mapped = oldToNew.IsEmpty ? id : oldToNew[id];
            if ((uint)mapped >= (uint)after.Controls.Length || destination.ControlLevels[mapped] < 0 || pinned[mapped] ||
                Math.Sqrt(before.Controls[id].OffsetFrom(after.Controls[mapped]).LengthSquared) > 1e-6)
                return false;
            retainedIds.Add(mapped);
        }

        if (!TryCloseHolds(destination, retainedIds, pinned, partners))
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        retained = [.. retainedIds];
        return true;
    }

    private bool TryReadHoldLayout(FormRefinedHistory input, [NotNullWhen(true)] out FormLevelLayout? layout,
        CancellationToken cancellationToken)
    {
        layout = null;
        return input is not null && TryBuildLevelLayout(input.Splits.AsSpan(), out layout, input.DeletedFaces.AsSpan(),
            input.Levels.AsSpan(), input.Creases.AsSpan(), input.CornerSharpness.AsSpan(), cancellationToken);
    }

    private bool TryReadHoldDepth(FormRefinedHistory input, int depth, [NotNullWhen(true)] out CatmullClarkRefinement? cage,
        CancellationToken cancellationToken)
    {
        ReadOnlySpan<FormCageLevel> levels = input.Levels.IsDefaultOrEmpty
            ? new FormCageLevel[depth + 1] : input.Levels.AsSpan(0, depth + 1);
        return TryReplayLevels(depth, levels, out cage, input.Creases.AsSpan(), input.CornerSharpness.AsSpan(), cancellationToken);
    }

    private static bool TryHoldPartners(FormLevelLayout layout, ReadOnlySpan<int> mirror,
        FormCircularSymmetry3d? symmetry, out int[] partners)
    {
        partners = [];
        var net = layout.Evaluator;
        if (symmetry is null)
        {
            if (mirror.IsEmpty)
                return true;
            if (mirror.Length != net.Controls.Length)
                return false;
            for (var i = 0; i < mirror.Length; i++)
                if ((uint)mirror[i] >= (uint)mirror.Length || mirror[mirror[i]] != i)
                    return false;
            partners = mirror.ToArray();
        }
        else
        {
            if (!mirror.IsEmpty || symmetry.Partners.Length != net.Controls.Length)
                return false;
            var faces = new CageQuad[net.Faces.Length];
            for (var i = 0; i < faces.Length; i++)
            {
                var cycle = net.Faces[i];
                faces[i] = new(cycle[0], cycle[1], cycle[2], cycle[3]);
            }
            var evaluator = new FormControlCage3d(net.Controls.AsSpan(), faces);
            if (!FormCircularSymmetry3d.TryCreate(evaluator, symmetry.Point, symmetry.Direction, symmetry.Sectors,
                    symmetry.Partners, out _))
                return false;
            partners = symmetry.Partners.ToArray();
        }
        return true;
    }

    private static bool TryCloseHolds(FormLevelLayout layout, SortedSet<int> ids, bool[] pinned, int[] partners)
    {
        if (partners.Length == 0)
            return true;
        foreach (var seed in ids.ToArray())
        {
            var id = partners[seed];
            while (ids.Add(id))
            {
                if (pinned[id] || layout.ControlLevels[id] < 0)
                    return false;
                id = partners[id];
            }
        }
        return true;
    }
}
