// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts Form::hierarchical_creases, feature-forms/src/hierarchy.rs::with_evaluator
// and engine/src/cmd/forms_prototype.rs::topology.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial class FormControlCage3d
{
    /// <summary>Sets or clears creases on base elements and visible local paths of an ordinary quad hierarchy.</summary>
    /// <param name="splits">Face refinements in creation order.</param>
    /// <param name="levels">One authored level per depth, including the base.</param>
    /// <param name="edges">Base pairs or active logical edges, in either direction.</param>
    /// <param name="vertices">Base controls or visible local points.</param>
    /// <param name="sharpness">Sharpness from zero (remove) to ten (permanent).</param>
    /// <param name="edited">Updated levels, empty if the selection or hierarchy is invalid.</param>
    /// <param name="mirrorPartners">Optional reciprocal reflection map of evaluator IDs.</param>
    /// <param name="deletedFaces">Logical slots removed after splitting.</param>
    /// <param name="creases">Base edge constraints before level-zero overrides.</param>
    /// <param name="cornerSharpness">Base corner constraints before level-zero overrides.</param>
    /// <param name="cancellationToken">Cancels during replay or before publishing the result.</param>
    /// <returns>True for a valid edit, including an unchanged selection.</returns>
    /// <remarks>Base creases decay during subdivision. Local paths receive absolute terminal values on
    /// every evaluator segment. The caller supplies a validated mirror correspondence for the current net.
    /// Detach matching constraints and remove derived trim walls before editing.</remarks>
    public bool TrySetRefinedCreases(ReadOnlySpan<FormFaceRefinement> splits, ReadOnlySpan<FormCageLevel> levels,
        ReadOnlySpan<CageEdge> edges, ReadOnlySpan<int> vertices, double sharpness, out ImmutableArray<FormCageLevel> edited,
        ReadOnlySpan<int> mirrorPartners = default, ReadOnlySpan<int> deletedFaces = default,
        ReadOnlySpan<SubdivisionCrease> creases = default, ReadOnlySpan<double> cornerSharpness = default,
        CancellationToken cancellationToken = default)
    {
        edited = [];
        if (levels.IsEmpty || sharpness is not (>= 0 and <= 10) || edges.IsEmpty && vertices.IsEmpty ||
            !TryBuildLevelLayout(splits, out var layout, deletedFaces, levels, creases, cornerSharpness, cancellationToken))
            return false;
        var count = layout.ControlLevels.Length;
        if (!mirrorPartners.IsEmpty && mirrorPartners.Length != count)
            return false;
        for (var i = 0; i < mirrorPartners.Length; i++)
        {
            var other = mirrorPartners[i];
            if ((uint)other >= (uint)count || mirrorPartners[other] != i)
                return false;
        }

        var coarse = new HashSet<(int, int)>();
        var fine = new HashSet<(int, int)>();
        var points = new HashSet<int>();
        var root = new HashSet<(int, int)>();
        foreach (var face in _faces)
            for (var i = 0; i < 4; i++)
                root.Add(new CageEdge(face[i], face[(i + 1) % 4]).Key);

        bool SelectEdge(CageEdge edge)
        {
            if (root.Contains(edge.Key))
            {
                coarse.Add(edge.Key);
                return true;
            }
            if (!layout.Paths.TryGetValue(edge.Key, out var path))
                return false;
            for (var i = 1; i < path.Length; i++)
                fine.Add(new CageEdge(path[i - 1], path[i]).Key);
            return true;
        }

        foreach (var (a, b) in edges)
            if ((uint)a >= (uint)count || (uint)b >= (uint)count || !SelectEdge(new(a, b)) ||
                !mirrorPartners.IsEmpty && !SelectEdge(new(mirrorPartners[a], mirrorPartners[b])))
                return false;
        foreach (var vertex in vertices)
        {
            if ((uint)vertex >= (uint)count)
                return false;
            points.Add(vertex);
            if (!mirrorPartners.IsEmpty)
                points.Add(mirrorPartners[vertex]);
        }
        if (points.Any(id => id >= _controls.Length && layout.ControlLevels[id] < 0))
            return false;

        var proposal = levels.ToArray();
        var baseCount = _controls.Length;
        if (coarse.Count > 0 || points.Any(id => id < baseCount))
        {
            var current = proposal[0].Sharpness;
            var baseEdges = new SortedDictionary<(int, int), double>();
            var basePoints = new SortedDictionary<int, double>();
            if (current is not null)
            {
                foreach (var (edge, value) in current.Creases.AsSpan())
                    baseEdges[edge.Key] = value;
                foreach (var (id, value) in current.Corners.AsSpan())
                    basePoints[id] = value;
            }
            var initial = creases.ToArray().ToDictionary(c => c.Vertices.Key, c => c.Sharpness);
            foreach (var key in coarse)
            {
                if (sharpness == initial.GetValueOrDefault(key))
                    baseEdges.Remove(key);
                else
                    baseEdges[key] = sharpness;
            }
            foreach (var id in points)
            {
                if (id >= baseCount)
                    continue;
                if (sharpness == (cornerSharpness.IsEmpty ? 0 : cornerSharpness[id]))
                    basePoints.Remove(id);
                else
                    basePoints[id] = sharpness;
            }
            proposal[0] = proposal[0] with { Sharpness = LevelOverrides(baseEdges, basePoints) };
        }

        if (fine.Count > 0 || points.Any(id => id >= baseCount))
        {
            var depth = proposal.Length - 1;
            if (!TryReplayLevels(depth, proposal, out var cage, creases, cornerSharpness, cancellationToken))
                return false;
            proposal[depth] = proposal[depth] with { Sharpness = null };
            if (!TryReplayLevels(depth, proposal, out var inherited, creases, cornerSharpness, cancellationToken))
                return false;
            var desired = cage.Creases.ToDictionary(c => c.Vertices.Key, c => c.Sharpness);
            foreach (var key in fine)
                desired[key] = sharpness;
            var changes = new SortedDictionary<(int, int), double>();
            foreach (var (edge, old) in inherited.Creases)
            {
                desired.Remove(edge.Key, out var value);
                if (value != old)
                    changes[edge.Key] = value;
            }
            foreach (var (key, value) in desired)
                if (value > 0)
                    changes.Add(key, value);
            var corners = new SortedDictionary<int, double>();
            for (var i = 0; i < count; i++)
            {
                var value = i >= baseCount && points.Contains(i) ? sharpness : cage.CornerSharpness[i];
                if (value != inherited.CornerSharpness[i])
                    corners[i] = value;
            }
            proposal[depth] = proposal[depth] with { Sharpness = LevelOverrides(changes, corners) };
        }

        if (!TryReplayLevels(proposal.Length - 1, proposal, out _, creases, cornerSharpness, cancellationToken))
            return false;
        edited = [.. proposal];
        return true;
    }

    private static FormLevelSharpness? LevelOverrides(SortedDictionary<(int Start, int End), double> edges,
        SortedDictionary<int, double> corners) =>
        edges.Count == 0 && corners.Count == 0 ? null : new(
            [.. edges.Select(pair => new SubdivisionCrease(new(pair.Key.Start, pair.Key.End), pair.Value))],
            [.. corners.Select(pair => new FormCornerCrease(pair.Key, pair.Value))]);
}
