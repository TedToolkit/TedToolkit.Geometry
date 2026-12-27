// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/hierarchy/extrusion.rs::extrude_face_regions,
// hierarchy/extrusion/mirror.rs::{face_offsets,apply_offsets} and stable_extrusion.rs::transfer_creases.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A circular face extrusion with stable source slots and regenerated editing correspondence.</summary>
/// <param name="Extrusion">Control cage, cap indices and appended wall slots.</param>
/// <param name="Faces">Expanded face indices in ascending order. Each original slot now names its cap.</param>
/// <param name="History">Initial sharpness on the extruded cage for subsequent refinements.</param>
/// <param name="Layout">Evaluator mesh and logical charts including the new walls.</param>
/// <param name="Symmetry">Circular correspondence in the new control and face numbering.</param>
public sealed record FormCircularExtrusion(FormCageExtrusion3d Extrusion, ImmutableArray<int> Faces,
    FormRefinedHistory History, FormLevelLayout Layout, FormCircularSymmetry3d Symmetry);

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Extrudes selected root quads together with their circular partners.</summary>
    /// <param name="cage">Current base cage in the frame of this rotation.</param>
    /// <param name="selection">Distinct face indices in pick order.</param>
    /// <param name="displacement">Cap translation in the first selected sector of each region.</param>
    /// <param name="result">Completed edit and replacement correspondence, or null on refusal.</param>
    /// <param name="creases">Current symmetric edge sharpness.</param>
    /// <param name="cornerSharpness">Optional symmetric sharpness per source control.</param>
    /// <param name="cancellationToken">Cancels layout evaluation or correspondence checks.</param>
    /// <returns>True if the entire edit has a boundary and preserves the circular layout.</returns>
    /// <remarks>Faces touching a common control share one translation. A region joined to one of
    /// its own copies can move only along the rotation axis. Existing crease and corner values
    /// follow the surviving base and cap elements. Each new side wall occupies an appended slot.</remarks>
    /// <exception cref="OperationCanceledException">The edit was cancelled.</exception>
    public bool TryExtrudeFaces(FormControlCage3d cage, ReadOnlySpan<int> selection, Vector3d displacement,
        [NotNullWhen(true)] out FormCircularExtrusion? result, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default)
    {
        result = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (cage is null || selection.IsEmpty || selection.Length > cage.Faces.Length ||
            !displacement.IsFinite || selection.ToArray().Distinct().Count() != selection.Length ||
            !cage.TryBuildLevelLayout([], out var before, creases: creases, cornerSharpness: cornerSharpness,
                cancellationToken: cancellationToken) ||
            !TryRebindRefined(before, out var current, cancellationToken) || !current.Partners.SequenceEqual(Partners) ||
            !current.TryExpandFaceSelection(selection, out var expanded) ||
            !cage.TryExtrudeFaces(expanded, default, out var topology, allowZeroDisplacement: true) ||
            topology.Walls.IsEmpty || topology.Cage.Faces.Length > 10_000 ||
            !TryMoveCircularCaps(cage, topology, selection, expanded, displacement, out var moved))
            return false;

        var corners = new double[moved.Controls.Length];
        cornerSharpness.CopyTo(corners);
        foreach (var (source, cap) in topology.CapControls)
            corners[cap] = corners[source];
        var sharp = TransferCapCreases(moved, topology, creases);
        if (!moved.TryBuildLevelLayout([], out var after, creases: sharp.AsSpan(), cornerSharpness: corners,
                cancellationToken: cancellationToken) ||
            !TryRebindRefined(after, out var rebound, cancellationToken))
            return false;

        FormRefinedHistory history = new(Creases: sharp, CornerSharpness: [.. corners]);
        result = new(topology with { Cage = moved }, [.. expanded], history, after, rebound);
        return true;
    }

    private bool TryMoveCircularCaps(FormControlCage3d cage, FormCageExtrusion3d topology,
        ReadOnlySpan<int> selection, ReadOnlySpan<int> expanded, Vector3d displacement,
        [NotNullWhen(true)] out FormControlCage3d? moved)
    {
        moved = null;
        // Connect the expanded faces through their vertices. The smallest
        // face slot supplies the representative of each connected component.
        var parent = Enumerable.Range(0, cage.Faces.Length).ToArray();
        var owner = new int[cage.Controls.Length];
        Array.Fill(owner, -1);
        foreach (var face in expanded)
        {
            var quad = cage.Faces[face];
            for (var i = 0; i < 4; i++)
            {
                var id = quad[i];
                if (owner[id] < 0)
                    owner[id] = face;
                else
                {
                    var a = Root(face);
                    var b = Root(owner[id]);
                    parent[Math.Max(a, b)] = Math.Min(a, b);
                }
            }
        }

        // Selection order matters: the first authored member fixes the
        // unrotated vector for its orbit, even if a later pick has a lower ID.
        var shifts = new Dictionary<int, Vector3d>();
        var images = new int[Sectors];
        foreach (var picked in selection)
        {
            var root = Root(picked);
            if (shifts.ContainsKey(root))
                continue;
            var quad = cage.Faces[root];
            var vertex = Math.Min(Math.Min(quad.A, quad.B), Math.Min(quad.C, quad.D));
            var joined = false;
            for (var step = 0; step < Sectors; step++)
            {
                if (owner[vertex] < 0)
                    return false;
                images[step] = Root(owner[vertex]);
                joined |= step > 0 && images[step] == root;
                vertex = _partners[vertex];
            }
            var axial = Direction.Scale(Direction.Dot(displacement));
            for (var step = 0; step < Sectors; step++)
            {
                var shift = joined ? axial : TurnVector(displacement, step);
                if (!shift.IsFinite || shift.Length < 1e-9)
                    return false;
                shifts[images[step]] = shift;
            }
        }

        var points = topology.Cage.Controls.ToArray();
        foreach (var (source, cap) in topology.CapControls)
            if (!shifts.TryGetValue(Root(owner[source]), out var delta) ||
                !FormControlCage3d.TryDisplaceControl(cage.Controls[source], delta, out points[cap]))
                return false;
        moved = new(points, topology.Cage.Faces);
        return true;

        int Root(int face)
        {
            while (face != parent[face])
            {
                parent[face] = parent[parent[face]];
                face = parent[face];
            }
            return face;
        }
    }

    private static ImmutableArray<SubdivisionCrease> TransferCapCreases(FormControlCage3d moved,
        FormCageExtrusion3d topology, ReadOnlySpan<SubdivisionCrease> creases)
    {
        if (creases.IsEmpty)
            return [];

        var edges = new HashSet<(int, int)>();
        foreach (var quad in moved.Faces)
            for (var i = 0; i < 4; i++)
                edges.Add(new CageEdge(quad[i], quad[(i + 1) % 4]).Key);

        var retained = new SortedDictionary<(int, int), double>();
        var cap = topology.CapControls;
        foreach (var (edge, sharpness) in creases)
        {
            if (edges.Contains(edge.Key))
                retained[edge.Key] = sharpness;
            if (cap.TryGetValue(edge.Start, out var a) && cap.TryGetValue(edge.End, out var b))
            {
                var key = new CageEdge(a, b).Key;
                if (edges.Contains(key))
                    retained[key] = sharpness;
            }
        }
        return retained.Select(pair => new SubdivisionCrease(new(pair.Key.Item1, pair.Key.Item2), pair.Value)).ToImmutableArray();
    }
}
