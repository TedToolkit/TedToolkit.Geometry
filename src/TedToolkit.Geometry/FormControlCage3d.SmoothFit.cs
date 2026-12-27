// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype.rs::smooth, forms_prototype.rs::{set_local,set_surface_local},
// forms_prototype/freeze.rs::without_frozen, feature-forms/src/symmetry.rs::constrain
// and doc/src/forms/profile.rs::{preview,boundary}.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormControlCage3d
{
    /// <summary>Fits a weighted smoothing step on an ordinary quad cage or a regular Form Surface guide grid.</summary>
    /// <param name="vertices">Distinct control IDs. Empty selects all face controls.</param>
    /// <param name="previewLevels">Subdivision levels before reading limit positions, zero through four.</param>
    /// <param name="surface">Step limit points and solve for controls. A profile always displays its own guides.</param>
    /// <param name="fitted">Absolute control positions to install, sorted by ID. Empty on refusal.</param>
    /// <param name="weights">One weight from zero through one per pick. Omit for full weights.</param>
    /// <param name="mode">Neighbour averaging or the component of that step in the tangent plane.</param>
    /// <param name="strength">Fraction of a full step, above zero and at most one.</param>
    /// <param name="iterations">Number of simultaneous steps from one through 100.</param>
    /// <param name="mirror">Saved plane in the local cage frame, with unit normal.</param>
    /// <param name="partners">Saved reciprocal mirror IDs for all controls. A control on the plane maps to itself.</param>
    /// <param name="profile">For a guide grid, the number of cells per row and the number of rows, each 1 through 16.</param>
    /// <param name="frozen">Distinct held controls, closed under the supplied symmetry.</param>
    /// <param name="creases">Authored edge sharpness before preview subdivision.</param>
    /// <param name="cornerSharpness">One sharpness per control, or empty.</param>
    /// <returns>Whether a nonempty editable selection survives and the requested positions can be fitted.</returns>
    /// <remarks>Work in the local frame of one base net. Mirror copies share the larger weight.
    /// A profile rim is excluded from every step. Frozen controls participate in the stencil but
    /// are dropped before constraining targets. The limit solve moves only selected controls
    /// and remains subject to the base response budget.</remarks>
    public bool TryFitSmoothSelection(ReadOnlySpan<int> vertices, int previewLevels, bool surface,
        out FormControlMove[] fitted, ImmutableArray<double> weights = default,
        FormCageSmoothing mode = FormCageSmoothing.Smooth, double strength = .5, int iterations = 1,
        Plane3d? mirror = null, ReadOnlySpan<int> partners = default, (int U, int V)? profile = null,
        ReadOnlySpan<int> frozen = default, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default)
    {
        fitted = [];
        var count = _controls.Length;
        if (count == 0 || previewLevels is < 0 or > 4 || frozen.Length > count || creases.Length > MaximumSmoothingCorners ||
            !cornerSharpness.IsEmpty && cornerSharpness.Length != count ||
            (mirror.HasValue ? partners.Length != count : !partners.IsEmpty))
            return false;

        var fixedPoints = new List<int>();
        if (profile is { } grid)
        {
            try
            {
                FormTargetPull.ValidateProfile(this, grid.U, grid.V);
            }
            catch (ArgumentException)
            {
                return false;
            }
            for (var j = 0; j <= grid.V; j++)
            for (var i = 0; i <= grid.U; i++)
                if (i == 0 || j == 0 || i == grid.U || j == grid.V)
                    fixedPoints.Add(j * (grid.U + 1) + i);
        }

        for (var i = 0; i < cornerSharpness.Length; i++)
        {
            if (cornerSharpness[i] is not (>= 0 and <= 10))
                return false;
            if (cornerSharpness[i] > 0)
                fixedPoints.Add(i);
        }
        var sharp = new List<CageEdge>();
        foreach (var crease in creases)
        {
            if (crease.Sharpness is not (>= 0 and <= 10))
                return false;
            if (crease.Sharpness > 0)
                sharp.Add(crease.Vertices);
        }

        var displayed = _controls;
        var solve = surface && profile is null;
        if (solve && (!WithinResponseBudget(previewLevels, 1) ||
            !TryReadSurface(_controls, previewLevels, creases, cornerSharpness, out displayed)))
            return false;
        var view = solve ? new FormControlCage3d(displayed, _faces) : this;
        if (!view.TrySmoothSelection(vertices, out var proposals, weights, mode, strength, iterations,
                mirrorPartners: partners, fixedBoundary: fixedPoints.Distinct().ToArray(), creasedEdges: sharp.ToArray()))
            return false;

        // A frozen control may affect the next simultaneous step before its own
        // position is removed. The fixed profile rim instead stays still throughout.
        var held = new HashSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)count || !held.Add(id))
                return false;
        if (mirror.HasValue)
            foreach (var id in held)
                if (!held.Contains(partners[id]))
                    return false;
        var targets = Array.FindAll(proposals, move => !held.Contains(move.Index));
        if (targets.Length == 0)
            return false;

        if (solve)
        {
            // set_surface_local constrains the displayed stations before the
            // response solve, then set_local constrains the resulting controls.
            if (mirror is { } plane && !TryMirrorSmoothTargets(targets, plane, partners, out targets))
                return false;
            if (!TryFitPositions(displayed, targets, previewLevels, creases, cornerSharpness, out targets))
                return false;
        }
        foreach (var move in targets)
            if (!(Math.Sqrt(move.Position.OffsetFrom(default).LengthSquared) <= MaximumEditableCoordinate))
                return false;
        if (mirror is { } finalPlane && !TryMirrorSmoothTargets(targets, finalPlane, partners, out targets))
            return false;
        foreach (var (index, point) in targets)
            if (held.Contains(index) || profile.HasValue && fixedPoints.Contains(index) ||
                !(Math.Sqrt(point.OffsetFrom(default).LengthSquared) <= MaximumEditableCoordinate))
                return false;
        fitted = targets;
        return true;
    }

    private static bool TryMirrorSmoothTargets(FormControlMove[] targets, Plane3d plane,
        ReadOnlySpan<int> partners, out FormControlMove[] result)
    {
        result = [];
        if (!plane.Origin.IsFinite || !plane.Normal.TryGetLengthAndDirection(out var length, out var normal) ||
            !(Math.Abs(length - 1) <= 1e-9))
            return false;
        var origin = normal.Dot(plane.Origin.OffsetFrom(default));
        var proposal = targets.ToDictionary(move => move.Index, move => move.Position);
        var positions = new SortedDictionary<int, Point3d>();
        foreach (var (id, point) in targets)
        {
            var other = partners[id];
            if (other == id)
            {
                positions[id] = point.Along(normal, origin - normal.Dot(point.OffsetFrom(default)));
                continue;
            }

            // The highest authored index supplies the local frame. A paired
            // target is reflected back before averaging the two displacements.
            var target = point;
            if (proposal.TryGetValue(other, out var copy))
            {
                if (other > id)
                    continue;
                target = point.OffsetFrom(default).Add(Reflect(copy).OffsetFrom(default)).Divide(2).AsPoint();
            }
            positions[id] = target;
            positions[other] = Reflect(target);
        }
        result = positions.Select(entry => new FormControlMove(entry.Key, entry.Value)).ToArray();
        return true;

        Point3d Reflect(Point3d p) => p.Along(normal, 2 * (origin - normal.Dot(p.OffsetFrom(default))));
    }
}
