// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype.rs::smooth, engine/src/forms_prototype.rs::{set_hierarchical,adopt_hierarchy},
// feature-forms/src/smooth.rs::smooth_points and feature-forms/src/symmetry.rs::constrain.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Fits a simultaneous smoothing step to the detail levels of a circular quad hierarchy.</summary>
    /// <param name="root">Base cage in the local frame of the rotational symmetry.</param>
    /// <param name="history">Current chart edits, including all visible and hidden evaluator controls.</param>
    /// <param name="vertices">Distinct visible evaluator controls. Empty selects the complete visible skin.</param>
    /// <param name="previewLevels">Display subdivisions before the limit evaluation, zero through four.</param>
    /// <param name="surface">Use displayed limit stations for both stepping and fitting when true, controls otherwise.</param>
    /// <param name="edited">Replacement details in level order on success, empty on refusal.</param>
    /// <param name="weights">A weight in [0, 1] per explicit selection. Omit for full weights.</param>
    /// <param name="mode">How interior controls step toward their neighbours.</param>
    /// <param name="strength">Fraction of each weighted step, greater than zero and at most one.</param>
    /// <param name="iterations">One through 100 simultaneous steps.</param>
    /// <param name="frozen">Visible evaluator controls held in cage space, including all turned copies.</param>
    /// <param name="cancellationToken">Cancels replay, response construction or final revalidation.</param>
    /// <returns>Whether any station moves and the fitted evaluator preserves the saved correspondence.</returns>
    /// <remarks>Use the circular binding of the current evaluator. The authored picks share weights
    /// one turn forward before stepping on their own editing levels. Held stations participate in
    /// the stencil but cannot vote on the targets. All remaining copies meet in one sector before
    /// the coupled fit. The replacement keeps the authored details and introduces changes on each
    /// control's birth level. Only ordinary quad charts and optional deletions are supported.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryFitLevelSmoothSelection(FormControlCage3d root, FormRefinedHistory history, ReadOnlySpan<int> vertices,
        int previewLevels, bool surface, out ImmutableArray<FormCageLevel> edited, ImmutableArray<double> weights = default,
        FormCageSmoothing mode = FormCageSmoothing.Smooth, double strength = .5, int iterations = 1,
        ReadOnlySpan<int> frozen = default, CancellationToken cancellationToken = default)
    {
        edited = [];
        cancellationToken.ThrowIfCancellationRequested();
        if (root is null || history is null || vertices.Length > _partners.Length || previewLevels is < 0 or > 4 ||
            frozen.Length > _partners.Length || !weights.IsDefault && weights.Length != vertices.Length ||
            !root.TryBuildLevelLayout(history.Splits.AsSpan(), out var layout, history.DeletedFaces.AsSpan(),
                history.Levels.AsSpan(), history.Creases.AsSpan(), history.CornerSharpness.AsSpan(), cancellationToken) ||
            !TryRebindRefined(layout, out var current, cancellationToken) || !current.Partners.SequenceEqual(_partners))
            return false;

        var birth = layout.ControlLevels;
        var held = new HashSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)birth.Length || birth[id] < 0 || !held.Add(id))
                return false;
        foreach (var id in held)
            if (!held.Contains(_partners[id]))
                return false;

        var selected = new SortedDictionary<int, double>();
        if (vertices.IsEmpty)
        {
            foreach (var face in layout.Skin.Faces)
                foreach (var id in face)
                    if (birth[id] >= 0)
                        selected[id] = 1;
        }
        else
        {
            for (var i = 0; i < vertices.Length; i++)
            {
                var id = vertices[i];
                var weight = weights.IsDefault ? 1 : weights[i];
                if ((uint)id >= (uint)birth.Length || birth[id] < 0 || weight is not (>= 0 and <= 1) ||
                    !selected.TryAdd(id, weight))
                    return false;
            }
        }

        // The source weights in moving.clone() are fixed. Each pick reads the
        // current destination and shares its larger weight with just that copy.
        foreach (var (id, weight) in selected.ToArray())
        {
            var partner = _partners[id];
            var shared = Math.Max(weight, selected.GetValueOrDefault(partner));
            selected[id] = selected[partner] = shared;
        }
        var grouped = new List<FormControlWeight>?[layout.Levels.Length];
        foreach (var (id, weight) in selected)
            (grouped[birth[id]] ??= []).Add(new(id, weight));
        var moving = new FormCageSmoothSelection[grouped.Length];
        for (var level = 0; level < moving.Length; level++)
            moving[level] = new(layout.Levels[level], grouped[level] is { } row ? [.. row] : []);

        cancellationToken.ThrowIfCancellationRequested();
        if (!FormControlCage3d.TryReadLevelLandings(layout.Evaluator, previewLevels, surface, out var points) ||
            !FormControlCage3d.TrySmoothRefinedControls(points, layout.Skin, moving, mode, strength, iterations, out var moved))
            return false;

        // without_frozen precedes set_hierarchical. Constrain the requested
        // positions once, in their authored space, before forming response rows.
        var active = Array.FindAll(moved, m => !held.Contains(m.Index));
        if (active.Length is 0 or > 256 || !TryConstrain(active, out var targets) || targets.Length > 256)
            return false;
        var levels = history.Levels;
        if (levels.IsDefaultOrEmpty)
            levels = [.. new FormCageLevel[layout.Levels.Length]];
        if (!root.TryFitRefinedPoints(levels.AsSpan(), birth.AsSpan(), targets, previewLevels, surface, out var proposal,
                frozen, history.Creases.AsSpan(), history.CornerSharpness.AsSpan(), cancellationToken) ||
            !root.TryReplayLevels(proposal.Length - 1, proposal.AsSpan(), out var candidate,
                history.Creases.AsSpan(), history.CornerSharpness.AsSpan(), cancellationToken) ||
            !TryRebindRefined(layout with { Evaluator = candidate }, out var rebound, cancellationToken) ||
            !rebound.Partners.SequenceEqual(_partners))
            return false;

        cancellationToken.ThrowIfCancellationRequested();
        edited = proposal;
        return true;
    }
}
