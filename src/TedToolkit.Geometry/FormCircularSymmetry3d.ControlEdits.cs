// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/forms_prototype/placement.rs::{set,set_surface,try_rigid,apply_affine},
// forms_prototype.rs::{set_local,set_surface_local}, and feature-forms/src/symmetry.rs::constrain.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>An edited local Form, its saved correspondence and its frame in model space.</summary>
/// <param name="Cage">Local controls with the original face IDs and winding.</param>
/// <param name="Symmetry">The compatible local axis and original control partners.</param>
/// <param name="Placement">Rigid frame taking the local cage into the model.</param>
/// <param name="WholeForm">Whether the complete request fitted a single placement or affine edit.</param>
public sealed record FormCircularControlEdit(FormControlCage3d Cage, FormCircularSymmetry3d Symmetry,
    Frame3d Placement, bool WholeForm);

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Fits a set of model-space control or limit positions, carrying the axis with a whole-Form edit.</summary>
    /// <param name="cage">Unrefined quad controls in the local frame in which the correspondence was saved.</param>
    /// <param name="targets">Distinct control IDs and absolute model-space targets in authored order.</param>
    /// <param name="surfaceLevels">Null for control positions. Zero through four selects limit positions
    /// after the given number of preview refinements.</param>
    /// <param name="edit">The local cage, symmetry and placement to install together, or null on refusal.</param>
    /// <param name="placement">Current local-to-model frame. Defaults to identity.</param>
    /// <param name="frozen">Held control IDs, closed under the authored rotation. A whole-Form fit carries them too.</param>
    /// <param name="creases">Symmetric authored edge sharpness for the limit evaluation.</param>
    /// <param name="cornerSharpness">Symmetric vertex sharpness per control, or empty.</param>
    /// <returns>Whether the positions can be installed without breaking the recorded cyclic correspondence.</returns>
    /// <remarks>All-control drags first try a proper rigid or affine transformation. A successful fit
    /// that skews the symmetry refuses the entire edit. Otherwise a local drag omits held controls,
    /// expands the picked targets around the axis and, for a limit edit, solves for all selected copies
    /// together before constraining the resulting control positions. The response budget counts those
    /// copies. This routine handles an ordinary base cage in a rigid placement.</remarks>
    public bool TryFitControlEdits(FormControlCage3d cage, ReadOnlySpan<FormControlMove> targets, int? surfaceLevels,
        [NotNullWhen(true)] out FormCircularControlEdit? edit, Frame3d placement = default,
        ReadOnlySpan<int> frozen = default, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default)
    {
        edit = null;
        if (cage is null || targets.IsEmpty || targets.Length > _partners.Length || frozen.Length > _partners.Length ||
            surfaceLevels is < 0 or > 4 || !(placement.Origin.OffsetFrom(default).MaximumMagnitude <= 100_000) ||
            !Transform3d.AreProperFrameAxes(placement.XAxis, placement.YAxis, placement.ZAxis, 1e-8) ||
            !TryCreate(cage, Point, Direction, Sectors, _partners, out var saved) ||
            !saved._faceImages.AsSpan().SequenceEqual(_faceImages))
            return false;
        if ((!creases.IsEmpty || !cornerSharpness.IsEmpty) &&
            (!cage.TryBuildLevelLayout([], out var layout, creases: creases, cornerSharpness: cornerSharpness) ||
             !TryRebindRefined(layout, out var current) || !current.Partners.SequenceEqual(_partners)))
            return false;

        var chosen = new HashSet<int>();
        foreach (var (index, point) in targets)
            if ((uint)index >= (uint)_partners.Length || !chosen.Add(index) || !point.IsFinite)
                return false;
        var held = new HashSet<int>();
        foreach (var id in frozen)
            if ((uint)id >= (uint)_partners.Length || !held.Add(id))
                return false;
        foreach (var id in held)
            if (!held.Contains(_partners[id]))
                return false;

        // try_rigid runs before without_frozen, the 256-station solve limit
        // and any averaging of multiple sector targets.
        if (chosen.Count == cage.Controls.Length)
        {
            var source = cage.Controls.ToArray();
            if (surfaceLevels is { } depth &&
                (cage.Faces.Length * (1 << (2 * depth)) > FormControlCage3d.MaximumFaces ||
                 !cage.TryReadFittedSurface(depth, creases, cornerSharpness, out source)))
                return false;
            var before = new Point3d[targets.Length];
            var after = new Point3d[targets.Length];
            for (var i = 0; i < targets.Length; i++)
            {
                before[i] = placement.ToWorld(source[targets[i].Index]);
                after[i] = targets[i].Position;
            }
            if (Transform3d.TryFitPointSets(before, after, out var fit))
                return TryPlaceNet(cage, placement, fit, out edit);
        }

        var remaining = new List<FormControlMove>();
        foreach (var (id, position) in targets)
            if (!held.Contains(id))
                remaining.Add(new(id, placement.ToLocal(position)));
        if (remaining.Count == 0)
            return false;
        var local = remaining.ToArray();
        if (surfaceLevels is { } levels)
        {
            if (!TryConstrain(local, out var stations) ||
                !cage.TryFitSurfacePoints(stations, levels, out local, creases, cornerSharpness))
                return false;
        }
        foreach (var move in local)
            if (!(Math.Sqrt(move.Position.OffsetFrom(default).LengthSquared) <= 100_000))
                return false;
        if (!TryConstrain(local, out var copies))
            return false;
        var controls = cage.Controls.ToArray();
        foreach (var (id, point) in copies)
        {
            if (held.Contains(id))
                return false;
            controls[id] = point;
        }
        var changed = new FormControlCage3d(controls, cage.Faces);
        if (!TryCreate(changed, Point, Direction, Sectors, _partners, out var rebound))
            return false;
        edit = new(changed, rebound, placement, false);
        return true;
    }

    private bool TryPlaceNet(FormControlCage3d cage, Frame3d frame, PointSetTransformFit fit,
        [NotNullWhen(true)] out FormCircularControlEdit? result)
    {
        result = null;
        var map = fit.Transform;
        var origin = map.Transform(frame.Origin);
        if (!(origin.OffsetFrom(default).MaximumMagnitude <= 100_000))
            return false;
        foreach (var control in cage.Controls)
            if (!(map.Transform(frame.ToWorld(control)).OffsetFrom(default).MaximumMagnitude <= 100_000))
                return false;

        if (fit.IsRigid)
        {
            var x = map.Transform(frame.XAxis);
            var y = map.Transform(frame.YAxis);
            var z = map.Transform(frame.ZAxis);
            if (!Transform3d.AreProperFrameAxes(x, y, z, 1e-8) ||
                !Frame3d.TryReadOrthonormalAxes(origin, x, y, out var placed))
                return false;
            result = new(cage, this, placed, true);
            return true;
        }

        // apply_affine installs a fresh orthonormal frame. Retain the linear
        // remainder in the cage and transform the saved local axis with it.
        if (!map.TryMapFrameAxes(frame.XAxis, frame.YAxis, out var axes) ||
            !Frame3d.TryReadOrthonormalAxes(origin, axes.X, axes.Y, out var next))
            return false;
        var controls = cage.Controls.ToArray();
        for (var i = 0; i < controls.Length; i++)
        {
            var local = Image(controls[i].OffsetFrom(default));
            if (!(local.MaximumMagnitude <= 100_000))
                return false;
            controls[i] = local.AsPoint();
        }

        var centre = Image(Point.OffsetFrom(default));
        if (!Image(Direction).TryGetLengthAndDirection(out var length, out var axis) || !(length > 1e-9))
            return false;
        centre = centre.Subtract(axis.Scale(centre.Dot(axis)));
        if (centre.Length <= 1e-9)
            centre = default;
        if (Math.Abs(axis.Y) <= 1e-12 && Math.Abs(axis.Z) <= 1e-12)
            axis = new(Math.Sign(axis.X), 0, 0);
        else if (Math.Abs(axis.X) <= 1e-12 && Math.Abs(axis.Z) <= 1e-12)
            axis = new(0, Math.Sign(axis.Y), 0);
        else if (Math.Abs(axis.X) <= 1e-12 && Math.Abs(axis.Y) <= 1e-12)
            axis = new(0, 0, Math.Sign(axis.Z));

        var scaled = new FormControlCage3d(controls, cage.Faces);
        if (!TryCreate(scaled, centre.AsPoint(), axis, Sectors, _partners, out var rebound))
            return false;
        result = new(scaled, rebound, next, true);
        return true;

        Vector3d Image(Vector3d vector) => next.ToLocal(map.Transform(frame.ToWorld(vector)));
    }
}
