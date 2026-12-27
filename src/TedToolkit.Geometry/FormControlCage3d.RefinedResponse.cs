// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/hierarchy.rs::{basis,add_deltas} and
// engine/src/forms_prototype.rs::set_hierarchical, forms_prototype/freeze.rs::held_response.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormControlCage3d
{
    /// <summary>Places selected points of a refined Form by editing sparse details at their original levels.</summary>
    /// <param name="levels">The authored levels from base to evaluator, before the edit.</param>
    /// <param name="controlLevels">Evaluator control IDs mapped to their editing levels. Mark nonselectable vertices with −1.</param>
    /// <param name="targets">Distinct absolute positions in the local cage frame. Supply any symmetry partners explicitly.</param>
    /// <param name="previewLevels">Display refinements of the evaluator, from zero through four.</param>
    /// <param name="surface">Fit visible limit positions when true or evaluator controls when false.</param>
    /// <param name="edited">The replacement detail levels on success, empty on refusal.</param>
    /// <param name="frozen">Control indices to hold. Selected frozen points are omitted from the request.</param>
    /// <param name="creases">Initial sharp edges before the first authored overrides.</param>
    /// <param name="cornerSharpness">Initial sharpness per control, or empty.</param>
    /// <param name="cancellationToken">Cancels before each basis replay or before adopting the result.</param>
    /// <returns>True if at least one unfrozen control was selected and all requested edits fit.</returns>
    /// <remarks>Every response column inserts one scalar detail at the control's birth and replays the remaining masks.
    /// Frozen points are held in evaluator control space even when the targets are limit positions. The solve allows
    /// at most 256 moved and coupled frozen points, and four million target-triangle pairs. The supplied levels
    /// describe ordinary quad refinements with a common original control prefix.</remarks>
    /// <exception cref="OperationCanceledException">The edit was cancelled.</exception>
    public bool TryFitRefinedPoints(ReadOnlySpan<FormCageLevel> levels, ReadOnlySpan<int> controlLevels,
        ReadOnlySpan<FormControlMove> targets, int previewLevels, bool surface, out ImmutableArray<FormCageLevel> edited,
        ReadOnlySpan<int> frozen = default, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default)
    {
        edited = [];
        if (levels.Length is < 1 or > 5 || _faces.Length == 0 || previewLevels is < 0 or > 4 || targets.IsEmpty ||
            targets.Length > controlLevels.Length || frozen.Length > controlLevels.Length ||
            !TryReplayLevels(levels.Length - 1, levels, out var original, creases, cornerSharpness, cancellationToken) ||
            controlLevels.Length != original.Controls.Length)
            return false;

        var held = new SortedSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)controlLevels.Length || (uint)controlLevels[id] >= (uint)levels.Length || !held.Add(id))
                return false;
        var selected = new SortedDictionary<int, Point3d>();
        foreach (var (id, position) in targets)
        {
            if ((uint)id >= (uint)controlLevels.Length || (uint)controlLevels[id] >= (uint)levels.Length)
                return false;
            if (!held.Contains(id) && (!position.IsFinite || !selected.TryAdd(id, position)))
                return false;
        }
        var cost = 2L * original.Faces.Length * (1 << (2 * previewLevels));
        var limit = (int)Math.Min(256, 4_000_000L / Math.Max(1, cost));
        if (selected.Count == 0 || selected.Count > limit || !TryResponseValues(original, previewLevels, surface, out var displayed))
            return false;

        var ids = selected.Keys.ToList();
        var rhs = new Vector3d[ids.Count];
        var unchanged = true;
        for (var i = 0; i < ids.Count; i++)
        {
            rhs[i] = selected[ids[i]].OffsetFrom(displayed[ids[i]]);
            if (!(Math.Sqrt(rhs[i].LengthSquared) < 1e-12))
                unchanged = false;
        }
        if (unchanged)
        {
            edited = [.. levels];
            return true;
        }

        // The first rows constrain the requested space. Additional rows constrain
        // actual evaluator controls. A newly held control can reach other held IDs.
        var zero = new FormControlCage3d(new Point3d[_controls.Length], _faces);
        var basis = new FormCageLevel[levels.Length];
        for (var i = 0; i < levels.Length; i++)
            basis[i] = new(Sharpness: levels[i].Sharpness);
        var columns = new List<double[]>();
        var seen = new HashSet<int>(ids);
        for (var j = 0; j < ids.Count; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var id = ids[j];
            var at = controlLevels[id];
            if ((uint)at >= (uint)levels.Length)
                return false;
            basis[at] = new([new(id, new(1, 0, 0))], levels[at].Sharpness);
            if (!zero.TryReplayLevels(basis.Length - 1, basis, out var unit, creases, cornerSharpness, cancellationToken) ||
                !TryResponseValues(unit, previewLevels, surface, out var evaluated))
                return false;
            basis[at] = new(Sharpness: levels[at].Sharpness);

            foreach (var fixedId in held)
                if (unit.Controls[fixedId].X != 0 && seen.Add(fixedId))
                {
                    ids.Add(fixedId);
                    if (ids.Count > limit)
                        return false;
                }
            var values = new double[ids.Count];
            for (var i = 0; i < ids.Count; i++)
                values[i] = i < selected.Count ? evaluated[ids[i]].X : unit.Controls[ids[i]].X;
            columns.Add(values);
        }

        var matrix = new double[ids.Count][];
        for (var i = 0; i < ids.Count; i++)
        {
            matrix[i] = new double[ids.Count];
            for (var j = 0; j < ids.Count; j++)
                if (i < columns[j].Length)
                    matrix[i][j] = columns[j][i];
        }
        Array.Resize(ref rhs, ids.Count);
        if (!TrySolveResponse(matrix, rhs, out var delta))
            return false;

        // Update existing rows in place in a private copy, preserving authored
        // order. Refuse the entire operation if a single level or hold is invalid.
        var proposal = levels.ToArray();
        var rows = new List<FormControlDisplacement>?[levels.Length];
        for (var i = 0; i < ids.Count; i++)
        {
            var index = ids[i];
            var depth = controlLevels[index];
            var prior = proposal[depth].Details;
            var row = rows[depth] ??= prior.IsDefaultOrEmpty ? [] : [.. prior];
            var slot = row.FindIndex(d => d.Index == index);
            var change = slot < 0 ? delta[i] : row[slot].Offset.Add(delta[i]);
            if (!change.IsFinite)
                return false;
            if (slot < 0)
                row.Add(new(index, change));
            else
                row[slot] = new(index, change);
        }
        for (var i = 0; i < rows.Length; i++)
            if (rows[i] is { } row)
                proposal[i] = proposal[i] with { Details = [.. row] };

        if (!TryReplayLevels(levels.Length - 1, proposal, out var candidate, creases, cornerSharpness, cancellationToken))
            return false;
        foreach (var id in held)
            if (candidate.Controls[id].OffsetFrom(original.Controls[id]).Length > 1e-6)
                return false;
        cancellationToken.ThrowIfCancellationRequested();
        edited = [.. proposal];
        return true;
    }

    private static bool TryResponseValues(CatmullClarkRefinement net, int previewLevels, bool surface, out Point3d[] displayed)
    {
        displayed = [];
        var count = net.Controls.Length;
        if (!surface)
        {
            displayed = net.Controls.ToArray();
            return true;
        }

        for (var i = 0; i < previewLevels; i++)
        {
            if (!CatmullClarkSubdivision3d.TryRefine(net.Controls.AsSpan(), net.Faces.AsSpan(), out var next,
                    net.Creases.AsSpan(), net.CornerSharpness.AsSpan()))
                return false;
            net = next;
        }
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(net.Controls.AsSpan(), net.Faces.AsSpan(), out var limits,
                net.Creases.AsSpan(), net.CornerSharpness.AsSpan()))
            return false;
        displayed = previewLevels == 0 ? limits : limits[..count];
        return true;
    }
}
