// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts feature-forms/src/make_symmetric.rs::{made,creases} and lib.rs::Cage::topology.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

public sealed partial record FormCircularProjection3d
{
    /// <summary>Copies the original sharpness of a circular projection onto its repeated controls and edges.</summary>
    /// <param name="creases">Original undirected cage edges with authored sharpness in [0, 10].</param>
    /// <param name="cornerSharpness">One value in [0, 10] per original control, or empty for a smooth net.</param>
    /// <param name="repeatedCreases">Repeated edge constraints, empty on refusal.</param>
    /// <param name="repeatedCorners">Dense sharpness by control ID in the projected cage, empty on refusal.</param>
    /// <returns>Whether the cage, correspondence and original sharpness inputs agree.</returns>
    /// <remarks>Within each orbit, count retained endpoints before reading any sharpness.
    /// The highest count decides, with the sharper value winning a tie. An unmarked station
    /// in the retained sector can therefore erase a crease elsewhere. Averaging retains
    /// all controls. An unchanged edge map preserves the original row order and orientation.
    /// A changed map lists positive edges in ascending order of their canonical endpoints.</remarks>
    public bool TryRepeatSharpness(ReadOnlySpan<SubdivisionCrease> creases, ReadOnlySpan<double> cornerSharpness,
        out ImmutableArray<SubdivisionCrease> repeatedCreases, out ImmutableArray<double> repeatedCorners)
    {
        repeatedCreases = [];
        repeatedCorners = [];
        if (Cage is null || Symmetry is null || Kept.IsDefault || Kept.Length != Cage.Controls.Length ||
            !cornerSharpness.IsEmpty && cornerSharpness.Length != Kept.Length || creases.Length > Cage.Faces.Length * 4 ||
            !FormCircularSymmetry3d.TryDerive(Cage, Symmetry.Point, Symmetry.Direction, Symmetry.Sectors, out var bound) ||
            !bound.Partners.SequenceEqual(Symmetry.Partners))
            return false;

        // An axis point is always retained. The remaining cycles each have
        // one retained point for a sector or all their points for an average.
        var average = Kept.All(keep => keep);
        var seen = new bool[Kept.Length];
        var corners = new double[Kept.Length];
        for (var id = 0; id < seen.Length; id++)
        {
            if (seen[id])
                continue;
            var cycle = bound.GetOrbit(id);
            var kept = 0;
            var sharpness = 0d;
            foreach (var copy in cycle)
            {
                seen[copy] = true;
                var value = cornerSharpness.IsEmpty ? 0 : cornerSharpness[copy];
                if (value is not (>= 0 and <= 10))
                    return false;
                if (Kept[copy])
                {
                    kept++;
                    sharpness = Math.Max(sharpness, value);
                }
            }
            if (kept != (average ? cycle.Length : 1))
                return false;
            foreach (var copy in cycle)
                corners[copy] = sharpness;
        }

        var available = new HashSet<(int, int)>();
        foreach (var face in Cage.Faces)
            for (var i = 0; i < 4; i++)
                available.Add(new CageEdge(face[i], face[(i + 1) % 4]).Key);
        var given = new Dictionary<(int, int), double>();
        foreach (var (edge, value) in creases)
            if (value is not (>= 0 and <= 10) || !available.Contains(edge.Key) || !given.TryAdd(edge.Key, value))
                return false;

        var visited = new HashSet<(int, int)>();
        var repeated = new SortedDictionary<(int, int), double>();
        var partners = bound.Partners;
        // An undirected edge can return early with its endpoints swapped.
        // Visit each distinct copy once, including those without a source row.
        var orbit = new (int Start, int End)[bound.Sectors];
        foreach (var key in given.Keys)
        {
            if (visited.Contains(key))
                continue;
            var count = 0;
            var most = -1;
            var sharpness = 0d;
            var edge = key;
            do
            {
                visited.Add(edge);
                orbit[count++] = edge;
                var (a, b) = edge;
                var ends = (Kept[a] ? 1 : 0) + (Kept[b] ? 1 : 0);
                var value = given.GetValueOrDefault(edge);
                if (ends > most)
                {
                    most = ends;
                    sharpness = value;
                }
                else if (ends == most)
                    sharpness = Math.Max(sharpness, value);
                edge = new CageEdge(partners[a], partners[b]).Key;
            } while (edge != key);

            if (sharpness > 0)
                for (var i = 0; i < count; i++)
                    repeated.Add(orbit[i], sharpness);
        }

        var unchanged = given.Count == repeated.Count &&
            given.All(row => repeated.TryGetValue(row.Key, out var value) && value == row.Value);
        repeatedCreases = unchanged
            ? [.. creases]
            : [.. repeated.Select(row => new SubdivisionCrease(new(row.Key.Item1, row.Key.Item2), row.Value))];
        repeatedCorners = [.. corners];
        return true;
    }
}
