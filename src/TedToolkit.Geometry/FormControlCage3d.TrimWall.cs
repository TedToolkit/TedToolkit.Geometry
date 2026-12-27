// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/hierarchy/{trim_wall,trim}.rs and
// engine/src/cmd/forms_prototype.rs::smooth for a rim outside the evaluator.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>A single wall carried by the boundary between visible and deleted evaluator faces.</summary>
/// <param name="Foot">Logical edge oriented by the surviving chart.</param>
/// <param name="Owner">Visible face slot at the attachment.</param>
/// <param name="Rim">Derived control IDs following the evaluator IDs, in foot order.</param>
/// <param name="Stations">Limit positions along the foot in the visible chart direction.</param>
/// <param name="Wall">Translated logical endpoints, limit stations and strip normals.</param>
public sealed record FormTrimWallPreview(CageEdge Foot, int Owner, CageEdge Rim,
    ImmutableArray<Point3d> Stations, SubdivisionTrimWall3d Wall);

public sealed partial class FormControlCage3d
{
    /// <summary>Relocates a ruled wall on a refined sheet after a control or surface edit.</summary>
    /// <param name="history">Ordinary authored quad splits with at least one deleted leaf.</param>
    /// <param name="edge">A selectable segment bordering one deleted and one visible region.</param>
    /// <param name="offset">Translation from the trim to the top, in cage coordinates.</param>
    /// <param name="previewLevels">Subdivision steps before reading limit stations, from zero through four.</param>
    /// <param name="preview">A derived wall on success, null on refusal.</param>
    /// <param name="cancellationToken">Cancels the hierarchy replay.</param>
    /// <returns>True if every foot segment is supported on both sides by the original evaluator.</returns>
    /// <remarks>Endpoints are translated from control space. Limit stations use the same mask as
    /// surface picks. The derived rim has no independent detail rows. A crease assignment at a
    /// local depth prevents attachment. Use the regular extrusion tool on an open cage edge.</remarks>
    public bool TryReadTrimWall(FormRefinedHistory history, CageEdge edge, Vector3d offset, int previewLevels,
        [NotNullWhen(true)] out FormTrimWallPreview? preview, CancellationToken cancellationToken = default)
    {
        preview = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (previewLevels is < 0 or > 4 || !CatmullClarkSubdivision3d.IsTrimWallDisplacement(offset) ||
            history is null || history.DeletedFaces.IsDefaultOrEmpty ||
            !history.Levels.IsDefaultOrEmpty && history.Levels.Skip(1).Any(row => row.Sharpness is not null) ||
            !TryReadHoldLayout(history, out var layout, cancellationToken) ||
            !layout.Paths.TryGetValue(edge.Key, out var path) || path.Length < 2)
            return false;

        // A skin edge alone could be an original open edge. Every station
        // interval must retain a hidden face on the other side of the chart.
        var uses = new Dictionary<(int, int), (int? Owner, int Hidden)>();
        for (var i = 1; i < path.Length; i++)
            if (!uses.TryAdd(new CageEdge(path[i - 1], path[i]).Key, default))
                return false;
        var net = layout.Evaluator;
        CageEdge? directed = null;
        for (var f = 0; f < net.Faces.Length; f++)
        {
            var face = net.Faces[f];
            for (var k = 0; k < face.Length; k++)
            {
                var span = new CageEdge(face[k], face[(k + 1) % face.Length]);
                if (!uses.TryGetValue(span.Key, out var count))
                    continue;
                if (layout.Owners[f] is { } slot)
                {
                    if (count.Owner is not null)
                        return false;
                    count.Owner = slot;
                    if (span.Start == path[0] || span.Start == path[^1])
                        directed = new(span.Start, span.Start == path[0] ? path[^1] : path[0]);
                }
                else
                    count.Hidden++;
                uses[span.Key] = count;
            }
        }
        var owner = uses[new CageEdge(path[0], path[1]).Key].Owner;
        if (owner is not { } logical || directed is not { } foot ||
            uses.Values.Any(c => c.Owner != logical || c.Hidden != 1) ||
            !TryResponseValues(net, previewLevels, true, out var surface))
            return false;

        var stations = new Point3d[path.Length];
        for (var i = 0; i < stations.Length; i++)
            stations[i] = surface[path[0] == foot.Start ? path[i] : path[^(i + 1)]];
        if (!CatmullClarkSubdivision3d.TryCreateTrimWall(stations, new(net.Controls[foot.Start], net.Controls[foot.End]),
                offset, out var wall))
            return false;
        cancellationToken.ThrowIfCancellationRequested();
        preview = new(foot, logical, new(net.Controls.Length, net.Controls.Length + 1), [.. stations], wall);
        return true;
    }

    /// <summary>Smooths the editable points of a perforated sheet and reconstructs its translated rim.</summary>
    /// <param name="history">Chart splits, authored details and deleted slots defining the source sheet.</param>
    /// <param name="edge">The existing trim attachment in either direction.</param>
    /// <param name="offset">Stored translation, preserved across the edit.</param>
    /// <param name="vertices">Distinct visible control and derived rim IDs. Empty selects the whole sheet.</param>
    /// <param name="previewLevels">Preview refinement count from zero through four.</param>
    /// <param name="surface">Smooth displayed limit points when true or evaluator controls when false.</param>
    /// <param name="edited">Replacement history on success, null when no editable control moves or the edit fails.</param>
    /// <param name="preview">The wall following its new foot, or null on refusal.</param>
    /// <param name="weights">One optional weight per explicit ID.</param>
    /// <param name="mode">Allow normal motion or even out spacing.</param>
    /// <param name="strength">Fraction of the step to apply, above zero through one.</param>
    /// <param name="iterations">Number of synchronous steps, from one through 100.</param>
    /// <param name="frozen">Held evaluator controls.</param>
    /// <param name="cancellationToken">Cancels evaluation before publishing an edit.</param>
    /// <returns>True if the sheet moves and its derived wall can be reconstructed.</returns>
    public bool TrySmoothWithTrimWall(FormRefinedHistory history, CageEdge edge, Vector3d offset, ReadOnlySpan<int> vertices,
        int previewLevels, bool surface, [NotNullWhen(true)] out FormRefinedHistory? edited,
        [NotNullWhen(true)] out FormTrimWallPreview? preview, ImmutableArray<double> weights = default,
        FormCageSmoothing mode = FormCageSmoothing.Smooth, double strength = .5, int iterations = 1,
        ReadOnlySpan<int> frozen = default, CancellationToken cancellationToken = default)
    {
        edited = null;
        preview = null;
        if (!weights.IsDefault && weights.Length != vertices.Length ||
            !TryReadTrimWall(history, edge, offset, previewLevels, out var original, cancellationToken) ||
            vertices.Length > original.Rim.End + 1)
            return false;

        var seen = new HashSet<int>();
        var selected = new List<int>();
        var picked = ImmutableArray.CreateBuilder<double>();
        for (var i = 0; i < vertices.Length; i++)
        {
            var id = vertices[i];
            var weight = weights.IsDefault ? 1d : weights[i];
            if ((uint)id > (uint)original.Rim.End || !seen.Add(id) || weight is not (>= 0 and <= 1))
                return false;
            if (id >= original.Rim.Start)
                continue;
            selected.Add(id);
            picked.Add(weight);
        }
        if (!vertices.IsEmpty && selected.Count == 0 ||
            !TrySmoothRefinedSelection(history.Splits.AsSpan(), history.Levels.AsSpan(), selected.ToArray(),
                previewLevels, surface, out var rows, picked.ToImmutable(), mode, strength, iterations,
                frozen: frozen, deletedFaces: history.DeletedFaces.AsSpan(), creases: history.Creases.AsSpan(),
                cornerSharpness: history.CornerSharpness.AsSpan(), cancellationToken: cancellationToken))
            return false;

        var next = history with { Levels = rows };
        if (!TryReadTrimWall(next, edge, offset, previewLevels, out preview, cancellationToken))
            return false;
        edited = next;
        return true;
    }
}
