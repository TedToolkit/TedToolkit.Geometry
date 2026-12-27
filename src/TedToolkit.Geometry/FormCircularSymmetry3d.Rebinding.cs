// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/symmetry.rs::{rederive,validate_reflection},
// engine/src/forms_prototype.rs::adopt_hierarchy and forms_prototype/symmetry.rs::validate_layout.

using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Rediscovers circular partners on an edited evaluator and checks its editing layout and sharpness.</summary>
    /// <param name="layout">The replacement net produced by <see cref="FormControlCage3d.TryBuildLevelLayout"/>.</param>
    /// <param name="rebound">The new correspondence in replacement indices, or null on refusal.</param>
    /// <param name="cancellationToken">Cancels the checks before the replacement is returned.</param>
    /// <returns>True when the evaluator geometry, oriented quads, sharpness, active regions and control depths repeat.</returns>
    /// <remarks>The original rotation axis and sector count carry over. A topology edit can introduce
    /// or renumber controls. The nearest station within 2e−6 mm determines each new partner, with
    /// lower IDs first on ties. Every control of the evaluator participates, even underneath a hole.
    /// Logical charts repeat by their full visible cycles, including junctions on long sides.</remarks>
    /// <exception cref="ArgumentNullException">The layout is null.</exception>
    /// <exception cref="OperationCanceledException">The check was cancelled.</exception>
    public bool TryRebindRefined(FormLevelLayout layout, [NotNullWhen(true)] out FormCircularSymmetry3d? rebound,
        CancellationToken cancellationToken = default)
    {
        ArgumentNullException.ThrowIfNull(layout);
        rebound = null;
        cancellationToken.ThrowIfCancellationRequested();
        var net = layout.Evaluator;
        if (net is null || net.Controls.IsDefaultOrEmpty || net.Controls.Length > FormControlCage3d.MaximumControls ||
            net.Faces.IsDefaultOrEmpty || net.Faces.Length > FormControlCage3d.MaximumFaces ||
            net.CornerSharpness.IsDefault || net.CornerSharpness.Length != net.Controls.Length ||
            net.Creases.IsDefault || net.Creases.Length > 4 * net.Faces.Length ||
            layout.ControlLevels.IsDefault || layout.ControlLevels.Length != net.Controls.Length || layout.Charts.IsDefaultOrEmpty)
            return false;

        var quads = new CageQuad[net.Faces.Length];
        foreach (var position in net.Controls)
            if (!position.IsFinite)
                return false;
        for (var i = 0; i < quads.Length; i++)
        {
            var face = net.Faces[i];
            if (face.IsDefault || face.Length != 4)
                return false;
            foreach (var id in face)
                if ((uint)id >= (uint)net.Controls.Length)
                    return false;
            quads[i] = new(face[0], face[1], face[2], face[3]);
        }

        // Evaluator indices belong to the new topology. An old permutation
        // need not even have the right length. Rebuild it before reading charts.
        var cage = new FormControlCage3d(net.Controls.AsSpan(), quads);
        if (!TryDerive(cage, Point, Direction, Sectors, out var candidate))
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        if (!candidate.TryReadLogicalImages(layout.Charts.AsSpan(), layout.ControlLevels.AsSpan(), out _))
            return false;

        // Check the actual terminal sharpness, including inherited edges and
        // corner overrides. A missing edge crease has sharpness zero.
        var partners = candidate._partners;
        for (var i = 0; i < partners.Length; i++)
        {
            var value = net.CornerSharpness[i];
            if (value is not (>= 0 and <= 10) || value != net.CornerSharpness[partners[i]])
                return false;
        }
        if (!net.Creases.IsEmpty)
        {
            var available = new HashSet<(int, int)>();
            foreach (var quad in quads)
                for (var i = 0; i < 4; i++)
                    available.Add(new CageEdge(quad[i], quad[(i + 1) % 4]).Key);
            var creased = new Dictionary<(int, int), double>();
            foreach (var (edge, sharpness) in net.Creases)
                if (sharpness is not (>= 0 and <= 10) || !available.Contains(edge.Key) ||
                    !creased.TryAdd(edge.Key, sharpness))
                    return false;
            foreach (var ((a, b), sharpness) in creased)
                if (creased.GetValueOrDefault(new CageEdge(partners[a], partners[b]).Key) != sharpness)
                    return false;
        }

        cancellationToken.ThrowIfCancellationRequested();
        // rederive copies the original definition. Keep its exact coefficients
        // across repeated edits rather than accumulating axis roundoff.
        rebound = new(Point, Direction, Sectors, partners, candidate._faceImages);
        return true;
    }
}
