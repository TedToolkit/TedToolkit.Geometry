// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/forms_prototype/symmetry.rs::{validate_layout,refine_symmetric},
// feature-forms/src/symmetry.rs::mirror_face_selection and hierarchy.rs::subdivide.

using System.Collections.Immutable;

namespace TedToolkit.Geometry;

/// <summary>A stored face slot in a Form hierarchy, indexed by its logical ID.</summary>
/// <param name="Boundary">All visible evaluator control IDs in boundary order, including T-junctions.
/// Leave empty or default to keep a retired slot in place. An active rectangular rim can expose
/// up to 64 distinct controls on its four sides.</param>
/// <param name="Corners">The authoring chart's lower left, lower right, upper right and upper left
/// evaluator controls. Leave null for a face that can be selected but has no editable rectangular chart.</param>
/// <param name="ExtentU">Width of the active leaf in the root patch's 16-unit parameter grid.</param>
/// <param name="ExtentV">Height of the active leaf in the same grid.</param>
/// <remarks>The first visible side can be only part of the first chart edge. Keep the authored
/// corner order even if subdivision has rotated the evaluator quad or exposed a point on its side.</remarks>
public readonly record struct FormLogicalFaceChart(ImmutableArray<int> Boundary, CageQuad? Corners = null,
    int ExtentU = 16, int ExtentV = 16);

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Expands logical faces of a locally refined Form through the saved control correspondence.</summary>
    /// <param name="charts">Logical slots in authoring order, including retired slots.</param>
    /// <param name="controlLevels">One entry per evaluator control. Use −1 for hidden controls and 0 through 4
    /// for the editing level of a selectable control, including selectable controls off the current rim.</param>
    /// <param name="selection">Active logical IDs. Picks can repeat or be empty.</param>
    /// <param name="expanded">Distinct stable logical IDs in ascending order. Empty on refusal.</param>
    /// <returns>Whether the layout repeats, editing levels agree and all selected IDs are active.</returns>
    /// <remarks>Bind the circular symmetry to the evaluator cage at the current depth. Every nonempty
    /// boundary must have an image with the same complete control set. A turned face may map to itself.</remarks>
    public bool TryExpandLogicalFaceSelection(ReadOnlySpan<FormLogicalFaceChart> charts, ReadOnlySpan<int> controlLevels,
        ReadOnlySpan<int> selection, out int[] expanded)
    {
        expanded = [];
        if (!TryReadLogicalImages(charts, controlLevels, out var images))
            return false;
        var result = new SortedSet<int>();
        foreach (var face in selection)
        {
            if ((uint)face >= (uint)images.Length || images[face] < 0)
                return false;
            var next = face;
            while (result.Add(next))
                next = images[next];
        }
        expanded = [.. result];
        return true;
    }

    /// <summary>Plans local splits on the selectable leaves of a circular Form hierarchy.</summary>
    /// <param name="charts">Logical slots in append order. Every retired leaf still counts toward the limit.</param>
    /// <param name="controlLevels">Editing levels in evaluator index order. Use −1 for hidden controls.</param>
    /// <param name="selection">One or more distinct IDs of active rectangular leaves.</param>
    /// <param name="countU">Power of two from 1 through 16 along the first authored edge.</param>
    /// <param name="countV">Power of two from 1 through 16 across that edge.</param>
    /// <param name="plan">One request per affected slot in U count, V count, face ID order. Empty on refusal.</param>
    /// <returns>True when the layout respects the bound correspondence and the whole plan fits the
    /// parameter grid and the 10,000 stored leaf slots.</returns>
    /// <remarks>Bind this symmetry to the current evaluator cage. Supply its resolved logical cycles,
    /// authoring levels and active leaf charts. The first edge of a turned chart determines which count
    /// goes in each direction. Multiple picks on one orbit merge by per-direction maxima.
    /// The plan precedes hierarchy replay, evaluator growth checks and construction of the next cage.</remarks>
    public bool TryPlanLogicalFaceRefinement(ReadOnlySpan<FormLogicalFaceChart> charts, ReadOnlySpan<int> controlLevels,
        ReadOnlySpan<int> selection, int countU, int countV, out FormFaceRefinement[] plan)
    {
        plan = [];
        if (selection.IsEmpty || selection.Length > charts.Length || !ValidCount(countU) || !ValidCount(countV) ||
            countU == 1 && countV == 1 || !TryReadLogicalImages(charts, controlLevels, out var images))
            return false;
        var requested = new (int U, int V)[charts.Length];
        foreach (var id in selection)
        {
            if ((uint)id >= (uint)charts.Length || requested[id].U != 0 ||
                images[id] < 0 || charts[id].Corners is null)
                return false;
            requested[id] = (countU, countV);
        }

        // The visible cycle identifies the orbit. Its four authored corners,
        // rather than four consecutive visible controls, carry the directions.
        foreach (var id in selection)
        {
            var current = id;
            var quad = charts[id].Corners.GetValueOrDefault();
            for (var turn = 1; turn < Sectors; turn++)
            {
                current = images[current];
                quad = new(_partners[quad.A], _partners[quad.B], _partners[quad.C], _partners[quad.D]);
                if (charts[current].Corners is not { } copy || !SameCorners(quad, copy))
                    return false;
                var same = OnEdge(quad.A, quad.B, copy.A, copy.B) || OnEdge(quad.A, quad.B, copy.C, copy.D);
                var (u, v) = same ? (countU, countV) : (countV, countU);
                ref var prior = ref requested[current];
                prior = (Math.Max(prior.U, u), Math.Max(prior.V, v));
            }
        }

        var slots = charts.Length;
        var edits = new List<FormFaceRefinement>();
        for (var face = 0; face < requested.Length; face++)
        {
            var (u, v) = requested[face];
            if (u == 0)
                continue;
            var chart = charts[face];
            slots += u * v;
            if (slots > MaxLogicalSlots || chart.ExtentU % u != 0 || chart.ExtentV % v != 0)
                return false;
            edits.Add(new(face, u, v));
        }
        plan = edits.OrderBy(edit => edit.CountU).ThenBy(edit => edit.CountV).ThenBy(edit => edit.Face).ToArray();
        return true;

        static bool ValidCount(int n) => n is 1 or 2 or 4 or 8 or 16;

        static bool OnEdge(int a, int b, int x, int y) => a == x && b == y || a == y && b == x;

        static bool SameCorners(CageQuad a, CageQuad b)
        {
            for (var i = 0; i < 4; i++)
                if (a[i] != b.A && a[i] != b.B && a[i] != b.C && a[i] != b.D)
                    return false;
            return true;
        }
    }

    private const int MaxLogicalSlots = 10_000;

    private bool TryReadLogicalImages(ReadOnlySpan<FormLogicalFaceChart> charts, ReadOnlySpan<int> levels, out int[] images)
    {
        images = [];
        if (charts.Length is 0 or > MaxLogicalSlots || levels.Length != _partners.Length)
            return false;
        for (var id = 0; id < levels.Length; id++)
            if (levels[id] is < -1 or > 4 || levels[id] != levels[_partners[id]])
                return false;

        // Layout identity is a set of evaluator IDs. The oriented evaluator
        // faces and the logical slots need not have the same count or order.
        // Each side of a depth-four rectangular leaf spans at most 16 evaluator edges.
        var lookup = new SortedDictionary<int[], int>(Comparer<int[]>.Create((a, b) => a.AsSpan().SequenceCompareTo(b)));
        for (var slot = 0; slot < charts.Length; slot++)
        {
            var chart = charts[slot];
            if (chart.Boundary.IsDefaultOrEmpty)
                continue;
            if (chart.Boundary.Length is < 3 or > 64)
                return false;
            var ids = chart.Boundary.ToArray();
            Array.Sort(ids);
            for (var j = 0; j < ids.Length; j++)
                if ((uint)ids[j] >= (uint)levels.Length || levels[ids[j]] < 0 || j > 0 && ids[j - 1] == ids[j])
                    return false;
            if (!lookup.TryAdd(ids, slot))
                return false;
            if (chart.Corners is { } quad)
            {
                if (chart.ExtentU is < 1 or > 16 || chart.ExtentV is < 1 or > 16)
                    return false;
                for (var k = 0; k < 4; k++)
                {
                    if (Array.BinarySearch(ids, quad[k]) < 0)
                        return false;
                    for (var m = 0; m < k; m++)
                        if (quad[m] == quad[k])
                            return false;
                }
            }
        }
        if (lookup.Count == 0)
            return false;
        var turns = new int[charts.Length];
        Array.Fill(turns, -1);
        foreach (var (ids, slot) in lookup)
        {
            var next = Array.ConvertAll(ids, id => _partners[id]);
            Array.Sort(next);
            if (!lookup.TryGetValue(next, out var copy))
                return false;
            turns[slot] = copy;
        }
        images = turns;
        return true;
    }
}
