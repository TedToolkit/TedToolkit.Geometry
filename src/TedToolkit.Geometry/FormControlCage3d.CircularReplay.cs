// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/forms_prototype/symmetry.rs::refine_symmetric,
// forms_prototype.rs::adopt_hierarchy and feature-forms/src/hierarchy.rs::subdivide.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>One accepted circular refinement, including the IDs to use on the next edit.</summary>
/// <param name="History">Accumulated logical splits and authored edits.</param>
/// <param name="Layout">Evaluated mesh and active leaf slots of the new hierarchy.</param>
/// <param name="Symmetry">Circular correspondence on the new evaluator.</param>
/// <param name="Frozen">Held evaluator controls after transfer and orbit expansion.</param>
public sealed record FormCircularRefinement(FormRefinedHistory History, FormLevelLayout Layout,
    FormCircularSymmetry3d Symmetry, ImmutableArray<int> Frozen);

public sealed partial class FormControlCage3d
{
    /// <summary>Applies a circular face refinement and checks the rebuilt layout before returning the edit.</summary>
    /// <param name="history">Current quad hierarchy, or an empty history for the original cage.</param>
    /// <param name="symmetry">Rotation and partner IDs on the current evaluator.</param>
    /// <param name="selection">Distinct live logical face slots, in any order.</param>
    /// <param name="countU">Number of children in the first selected chart direction.</param>
    /// <param name="countV">Number of children in the second selected chart direction.</param>
    /// <param name="refinement">A replayable edit, or null on refusal.</param>
    /// <param name="frozen">Current held control IDs in complete orbits.</param>
    /// <param name="cancellationToken">Cancels during layout evaluation and before publication.</param>
    /// <returns>True when the split, rotated copies and holds are all valid on the new evaluator.</returns>
    /// <remarks>Each split retains the parent slot and appends its children. Prior details keep their
    /// original levels. Deleted leaf IDs remain retired. The input is an ordinary quad hierarchy.</remarks>
    public bool TryRefineCircularFaces(FormRefinedHistory history, FormCircularSymmetry3d symmetry,
        ReadOnlySpan<int> selection, int countU, int countV, [NotNullWhen(true)] out FormCircularRefinement? refinement,
        ReadOnlySpan<int> frozen = default, CancellationToken cancellationToken = default)
    {
        refinement = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (symmetry is null || selection.IsEmpty || !TryReadHoldLayout(history, out var before, cancellationToken) ||
            !symmetry.TryRebindRefined(before, out var current, cancellationToken) ||
            !current.Partners.SequenceEqual(symmetry.Partners) ||
            !current.TryPlanLogicalFaceRefinement(before.Charts.AsSpan(), before.ControlLevels.AsSpan(),
                selection, countU, countV, out var plan))
            return false;

        var held = frozen.ToArray().ToHashSet();
        if (held.Count != frozen.Length)
            return false;
        foreach (var id in held)
            if ((uint)id >= (uint)before.ControlLevels.Length || before.ControlLevels[id] < 0 || !held.Contains(current.Partners[id]))
                return false;

        // Children of one count group are appended in ascending parent ID.
        // A new depth introduces empty detail rows above the authored ones.
        var splits = history.Splits.IsDefaultOrEmpty ? ImmutableArray.Create(plan) : history.Splits.AddRange(plan);
        if (!TrySplitCharts(splits.AsSpan(), history.DeletedFaces.AsSpan(), out _, out var depth))
            return false;
        var levels = history.Levels;
        if (!levels.IsDefaultOrEmpty && levels.Length < depth + 1)
            levels = levels.AddRange(new FormCageLevel[depth + 1 - levels.Length]);
        var next = history with { Splits = splits, Levels = levels };
        if (!TryReadHoldLayout(next, out var after, cancellationToken) ||
            !current.TryRebindRefined(after, out var rebound, cancellationToken))
            return false;

        int[] retained = [];
        if (!frozen.IsEmpty && !TryTransferRefinedHolds(history, this, next, frozen, out retained, symmetry: rebound,
                cancellationToken: cancellationToken))
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        refinement = new(next, after, rebound, [.. retained]);
        return true;
    }
}
