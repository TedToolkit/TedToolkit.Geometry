// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/hierarchy.rs::{subdivide,tags_at,raw_layout,level_faces},
// hierarchy/topology.rs::delete_faces and smooth.rs::smooth_points.

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace TedToolkit.Geometry;

/// <summary>The editing charts and smoothing neighbourhoods of a locally refined quad cage.</summary>
/// <param name="Evaluator">The complete, uniformly subdivided mesh, including faces beneath holes.</param>
/// <param name="Charts">Original and appended face slots. A retired or deleted slot has an empty boundary.</param>
/// <param name="ControlLevels">Editing depth of each visible evaluator control, or −1 for a hidden control.</param>
/// <param name="Owners">Logical slot covering each evaluator face, or null beneath a hole.</param>
/// <param name="Paths">Evaluator vertices along every visible edge, including both ends, smaller index first.</param>
/// <param name="Skin">Logical rims, constraints and directed first steps for the visible net.</param>
/// <param name="Levels">The supported faces, features and directed first steps of each editing depth.</param>
public sealed record FormLevelLayout(CatmullClarkRefinement Evaluator, ImmutableArray<FormLogicalFaceChart> Charts,
    ImmutableArray<int> ControlLevels, ImmutableArray<int?> Owners,
    ImmutableSortedDictionary<(int Start, int End), ImmutableArray<int>> Paths,
    FormCageSmoothNet Skin, ImmutableArray<FormCageSmoothNet> Levels);

public sealed partial class FormControlCage3d
{
    private const int ChartWidth = 16;
    private const int MaximumFaceSlots = 10_000;

    /// <summary>Replays local rectangular subdivisions and builds the logical net in evaluator control IDs.</summary>
    /// <param name="splits">Requests in execution order. Each selects a live logical face slot.</param>
    /// <param name="layout">The charts, complete evaluator and nets for smoothing, or null on refusal.</param>
    /// <param name="deletedFaces">Distinct live slots to delete together after subdivision. Omit for no holes.</param>
    /// <param name="levels">Edits at every depth starting with zero. Omit to keep the original sharpness and shape.</param>
    /// <param name="creases">Base cage edge sharpness before level-zero overrides.</param>
    /// <param name="cornerSharpness">Optional base sharpness for every control.</param>
    /// <param name="cancellationToken">Cancels replay and chart construction.</param>
    /// <returns>True when the request, charts and replay fit the hierarchy budgets and some skin remains.</returns>
    /// <remarks>Each split retires its slot and appends rows in increasing V, with U varying fastest.
    /// The depth is the finest split made, even after deletion. Every original quad is evaluated to that
    /// depth. The logical net exposes shared junctions across root boundaries by control ID.
    /// This overload handles ordinary quad charts without intervening topology changes. The optional
    /// deletion opens holes and preserves the evaluator beneath each one.</remarks>
    /// <exception cref="OperationCanceledException">Cancellation was requested.</exception>
    public bool TryBuildLevelLayout(ReadOnlySpan<FormFaceRefinement> splits,
        [NotNullWhen(true)] out FormLevelLayout? layout, ReadOnlySpan<int> deletedFaces = default,
        ReadOnlySpan<FormCageLevel> levels = default, ReadOnlySpan<SubdivisionCrease> creases = default,
        ReadOnlySpan<double> cornerSharpness = default, CancellationToken cancellationToken = default)
    {
        layout = null;
        cancellationToken.ThrowIfCancellationRequested();
        if (!TrySplitCharts(splits, deletedFaces, out var leaves, out var depth) ||
            !levels.IsEmpty && levels.Length != depth + 1)
            return false;
        if (levels.IsEmpty)
            levels = new FormCageLevel[depth + 1];
        if (!TryReplayLevelSequence(depth, levels, out var cages, creases, cornerSharpness, cancellationToken))
            return false;

        // A mesh control can have several addresses at a patch seam. In every
        // root, the chart grid has exactly one entry per evaluator corner.
        var divisions = 1 << depth;
        var pitch = divisions + 1;
        var area = pitch * pitch;
        var tags = new CageQuad[depth + 1][];
        tags[0] = new CageQuad[_faces.Length];
        for (var i = 0; i < _faces.Length; i++)
        {
            var start = i * area;
            tags[0][i] = new(start, start + divisions, start + area - 1, start + pitch * divisions);
        }
        for (var i = 1; i <= depth; i++)
            tags[i] = SplitTags(tags[i - 1]);

        var evaluator = cages[^1];
        var vertices = new int[_faces.Length * area];
        for (var i = 0; i < tags[depth].Length; i++)
        {
            var chart = tags[depth][i];
            for (var k = 0; k < 4; k++)
                vertices[chart[k]] = evaluator.Faces[i][k];
        }

        var owner = new int?[vertices.Length];
        var exposed = new bool[evaluator.Controls.Length];
        for (var leaf = 0; leaf < leaves.Count; leaf++)
        {
            var slot = leaves[leaf];
            if (!slot.Active)
                continue;
            var domain = slot.Domain(divisions);
            var start = slot.Root * area;
            for (var v = domain.V; v < domain.Top; v++)
                for (var u = domain.U; u < domain.Right; u++)
                    owner[start + v * pitch + u] = leaf;
            var corners = domain.Corners(pitch);
            for (var k = 0; k < 4; k++)
                exposed[vertices[start + corners[k]]] = true;
        }

        var assigned = new int[exposed.Length];
        Array.Fill(assigned, -1);
        for (var i = 0; i < assigned.Length; i++)
            if (exposed[i])
            {
                var birth = 0;
                while (i >= cages[birth].Controls.Length)
                    birth++;
                assigned[i] = birth;
            }

        var charts = ImmutableArray.CreateBuilder<FormLogicalFaceChart>(leaves.Count);
        var paths = ImmutableSortedDictionary.CreateBuilder<(int Start, int End), ImmutableArray<int>>();
        foreach (var leaf in leaves)
        {
            cancellationToken.ThrowIfCancellationRequested();
            if (!leaf.Active)
            {
                charts.Add(default);
                continue;
            }
            var rim = ImmutableArray.CreateBuilder<int>();
            var corners = leaf.Domain(divisions).Corners(pitch);
            var root = leaf.Root * area;
            for (var k = 0; k < 4; k++)
            {
                var start = root + corners[k];
                var end = root + corners[(k + 1) % 4];
                var step = k switch { 0 => 1, 1 => pitch, 2 => -1, _ => -pitch };
                var from = start;
                for (var at = start + step; ; at += step)
                {
                    if (exposed[vertices[at]])
                    {
                        rim.Add(vertices[from]);
                        AddLayoutPath(vertices, from, at, step, paths);
                        from = at;
                    }
                    if (at == end)
                        break;
                }
            }
            charts.Add(new(rim.ToImmutable(), new CageQuad(vertices[root + corners.A], vertices[root + corners.B],
                vertices[root + corners.C], vertices[root + corners.D]), leaf.Width, leaf.Height));
        }

        var owners = ImmutableArray.CreateBuilder<int?>(evaluator.Faces.Length);
        foreach (var tag in tags[depth])
            // Children start at inherited corners. On a quarter-turned cell,
            // the lowest row-major address lies on the B–D diagonal.
            owners.Add(owner[Math.Min(Math.Min(tag.A, tag.C), Math.Min(tag.B, tag.D))]);
        var nets = ImmutableArray.CreateBuilder<FormCageSmoothNet>(depth + 1);
        for (var i = 0; i <= depth; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            nets.Add(LevelNet(cages[i], tags[i], owners, vertices, 1 << (depth - i)));
        }

        var pathsById = paths.ToImmutable();
        var first = ImmutableDictionary.CreateBuilder<CageEdge, int>();
        foreach (var ((start, end), path) in pathsById)
        {
            first[new(start, end)] = path[1];
            first[new(end, start)] = path[^2];
        }
        var slots = charts.MoveToImmutable();
        var visible = slots.Where(face => !face.Boundary.IsDefaultOrEmpty).Select(face => face.Boundary);
        var skin = nets[^1] with { Faces = [.. visible], FirstSteps = first.ToImmutable() };
        layout = new(evaluator, slots, [.. assigned], owners.MoveToImmutable(), pathsById, skin, nets.MoveToImmutable());
        return true;
    }

    private readonly record struct FaceSlot(int Root, int U, int V, int Width, int Height, bool Active = true)
    {
        internal ChartDomain Domain(int divisions) =>
            new(U * divisions / ChartWidth, V * divisions / ChartWidth, (U + Width) * divisions / ChartWidth,
                (V + Height) * divisions / ChartWidth);
    }

    private readonly record struct ChartDomain(int U, int V, int Right, int Top)
    {
        internal CageQuad Corners(int pitch) =>
            new(V * pitch + U, V * pitch + Right, Top * pitch + Right, Top * pitch + U);
    }

    private bool TrySplitCharts(ReadOnlySpan<FormFaceRefinement> splits, ReadOnlySpan<int> deleted,
        out List<FaceSlot> leaves, out int depth)
    {
        depth = 0;
        leaves = [];
        if (_faces.Length is 0 or > MaximumFaceSlots || splits.Length > (MaximumFaceSlots - _faces.Length) / 2 ||
            deleted.Length >= MaximumFaceSlots)
            return false;
        for (var id = 0; id < _faces.Length; id++)
            leaves.Add(new(id, 0, 0, ChartWidth, ChartWidth));
        foreach (var (id, nu, nv) in splits)
        {
            if ((uint)id >= (uint)leaves.Count || !leaves[id].Active || nu is not (1 or 2 or 4 or 8 or 16) ||
                nv is not (1 or 2 or 4 or 8 or 16) || nu * nv == 1 || leaves.Count + nu * nv > MaximumFaceSlots)
                return false;
            var parent = leaves[id];
            if (parent.Width < nu || parent.Height < nv)
                return false;
            leaves[id] = parent with { Active = false };
            var width = parent.Width / nu;
            var height = parent.Height / nv;
            while ((ChartWidth >> depth) > Math.Min(width, height))
                depth++;
            for (var j = 0; j < nv; j++)
                for (var i = 0; i < nu; i++)
                    leaves.Add(new(parent.Root, parent.U + width * i, parent.V + height * j, width, height));
        }
        foreach (var id in deleted)
        {
            if ((uint)id >= (uint)leaves.Count || !leaves[id].Active)
                return false;
            leaves[id] = leaves[id] with { Active = false };
        }
        return leaves.Any(leaf => leaf.Active);
    }

    // Tags use flattened indices in a separate grid per root. Because its side
    // length is a power of two, every midpoint through the requested depth is
    // exactly an integer index. Each child starts at the inherited corner.
    private static CageQuad[] SplitTags(CageQuad[] parents)
    {
        var children = new CageQuad[4 * parents.Length];
        for (var i = 0; i < parents.Length; i++)
        {
            var quad = parents[i];
            var centre = (quad.A + quad.C) / 2;
            for (var k = 0; k < 4; k++)
                children[4 * i + k] = new(quad[k], (quad[k] + quad[(k + 1) % 4]) / 2,
                    centre, (quad[k] + quad[(k + 3) % 4]) / 2);
        }
        return children;
    }

    private static void AddLayoutPath(int[] vertices, int from, int to, int step,
        ImmutableSortedDictionary<(int Start, int End), ImmutableArray<int>>.Builder paths)
    {
        if (vertices[from] > vertices[to])
        {
            (from, to) = (to, from);
            step = -step;
        }
        var key = (vertices[from], vertices[to]);
        if (paths.ContainsKey(key))
            return;
        var path = ImmutableArray.CreateBuilder<int>((to - from) / step + 1);
        for (var i = from; ; i += step)
        {
            path.Add(vertices[i]);
            if (i == to)
                break;
        }
        paths.Add(key, path.MoveToImmutable());
    }

    private static FormCageSmoothNet LevelNet(CatmullClarkRefinement cage, CageQuad[] tags,
        ImmutableArray<int?>.Builder owners, int[] vertices, int finer)
    {
        var active = ImmutableArray.CreateBuilder<ImmutableArray<int>>();
        var first = ImmutableDictionary.CreateBuilder<CageEdge, int>();
        var descendants = finer * finer;
        for (var face = 0; face < tags.Length; face++)
        {
            var cycle = cage.Faces[face];
            var tag = tags[face];
            // The pin records first stations before testing overlap. A hidden
            // neighbour can disappear from this level's faces yet retain steps.
            if (finer > 1)
                for (var i = 0; i < 4; i++)
                {
                    var next = (i + 1) % 4;
                    var step = (tag[next] - tag[i]) / finer;
                    first[new(cycle[i], cycle[next])] = vertices[tag[i] + step];
                    first[new(cycle[next], cycle[i])] = vertices[tag[next] - step];
                }

            for (var i = 0; i < descendants; i++)
                if (owners[face * descendants + i].HasValue)
                {
                    active.Add(cycle);
                    break;
                }
        }
        var pinned = ImmutableArray.CreateBuilder<int>();
        for (var i = 0; i < cage.CornerSharpness.Length; i++)
            if (cage.CornerSharpness[i] > 0)
                pinned.Add(i);
        return new(active.ToImmutable(), cage.Creases, pinned.ToImmutable(), first.ToImmutable());
    }
}
