// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype.rs::smooth, engine/src/forms_prototype.rs::{set_local,set_surface_local},
// engine/src/forms_prototype/freeze.rs::without_frozen and feature-forms/src/symmetry.rs::constrain.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Smooths a selection on a circular base cage and fits all copies to their authored sectors.</summary>
    /// <param name="cage">Ordinary quad cage in the same local frame as this symmetry.</param>
    /// <param name="vertices">Distinct picked controls. Empty selects all controls referenced by a face.</param>
    /// <param name="previewLevels">Display subdivisions before evaluating limit positions, zero through four.</param>
    /// <param name="surface">Step and fit limit positions when true, controls otherwise.</param>
    /// <param name="fitted">Absolute control positions in control ID order, empty on refusal.</param>
    /// <param name="weights">Weight from zero through one per authored pick. Omit for full weights.</param>
    /// <param name="mode">Interior smoothing rule.</param>
    /// <param name="strength">Fraction of a full weighted step, greater than zero and at most one.</param>
    /// <param name="iterations">One through 100 simultaneous steps.</param>
    /// <param name="frozen">Distinct held controls, including all their circular copies.</param>
    /// <param name="creases">Symmetric control edge sharpness before preview subdivision.</param>
    /// <param name="cornerSharpness">Symmetric sharpness per original control, or empty.</param>
    /// <returns>Whether a control moved and the edit fits the cage and response budgets.</returns>
    /// <remarks>Only the original picks share their weights with their immediate positive partners,
    /// in ascending source ID order. After all steps the moved copies meet at their mean in one sector,
    /// then every sector receives the result. A station on the axis can only slide along it. Surface edits
    /// constrain first the displayed positions and then the controls returned by the response solve.
    /// This local operation assumes an ordinary unrefined cage without matching or profile attachments.</remarks>
    public bool TryFitSmoothSelection(FormControlCage3d cage, ReadOnlySpan<int> vertices, int previewLevels,
        bool surface, out FormControlMove[] fitted, ImmutableArray<double> weights = default,
        FormCageSmoothing mode = FormCageSmoothing.Smooth, double strength = .5, int iterations = 1,
        ReadOnlySpan<int> frozen = default, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default)
    {
        fitted = [];
        if (cage is null || vertices.Length > _partners.Length || previewLevels is < 0 or > 4 ||
            frozen.Length > _partners.Length || !weights.IsDefault && weights.Length != vertices.Length ||
            !TryCreate(cage, Point, Direction, Sectors, _partners, out _))
            return false;
        if ((!creases.IsEmpty || !cornerSharpness.IsEmpty) &&
            (!cage.TryBuildLevelLayout([], out var layout, creases: creases, cornerSharpness: cornerSharpness) ||
             !TryRebindRefined(layout, out var current) || !current.Partners.SequenceEqual(_partners)))
            return false;

        var held = new HashSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)_partners.Length || !held.Add(id))
                return false;
        foreach (var id in held)
            if (!held.Contains(_partners[id]))
                return false;

        var selected = new SortedDictionary<int, double>();
        if (vertices.IsEmpty)
        {
            foreach (var face in cage.Faces)
                for (var i = 0; i < 4; i++)
                    selected[face[i]] = 1;
        }
        else
        {
            for (var i = 0; i < vertices.Length; i++)
            {
                var id = vertices[i];
                var weight = weights.IsDefault ? 1 : weights[i];
                if ((uint)id >= (uint)_partners.Length || weight is not (>= 0 and <= 1) || !selected.TryAdd(id, weight))
                    return false;
            }
        }

        // moving.clone() fixes the source rows and their original weights.
        // Earlier picks may already have raised the destination's weight.
        // A copy added here is not itself a new pick.
        foreach (var (id, weight) in selected.ToArray())
        {
            var next = _partners[id];
            var shared = Math.Max(weight, selected.GetValueOrDefault(next));
            selected[id] = selected[next] = shared;
        }

        var pinned = new List<int>();
        for (var i = 0; i < cornerSharpness.Length; i++)
            if (cornerSharpness[i] > 0)
                pinned.Add(i);
        var sharp = new List<CageEdge>();
        foreach (var crease in creases)
            if (crease.Sharpness > 0)
                sharp.Add(crease.Vertices);

        var view = cage;
        if (surface)
        {
            if (cage.Faces.Length * (1 << (2 * previewLevels)) > FormControlCage3d.MaximumFaces ||
                !cage.TryReadFittedSurface(previewLevels, creases, cornerSharpness, out var displayed))
                return false;
            view = new(displayed, cage.Faces);
        }
        if (!view.TrySmoothSelection(selected.Keys.ToArray(), out var proposals, [.. selected.Values],
                mode, strength, iterations, fixedBoundary: pinned.ToArray(), creasedEdges: sharp.ToArray()))
            return false;
        var active = Array.FindAll(proposals, move => !held.Contains(move.Index));
        if (active.Length == 0)
            return false;

        // A control edit enters set_local directly. A displayed edit first
        // constrains every affected orbit for a simultaneous limit solve.
        if (surface)
        {
            if (!TryConstrain(active, out var stations) ||
                !cage.TryFitSurfacePoints(stations, previewLevels, out active, creases, cornerSharpness))
                return false;
        }

        foreach (var move in active)
            if (!(Math.Sqrt(move.Position.OffsetFrom(default).LengthSquared) <= 100_000))
                return false;
        if (!TryConstrain(active, out var positions))
            return false;
        foreach (var (id, point) in positions)
            if (held.Contains(id) || !(Math.Sqrt(point.OffsetFrom(default).LengthSquared) <= 100_000))
                return false;
        fitted = positions;
        return true;
    }
}
