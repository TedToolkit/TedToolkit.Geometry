// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/forms_prototype/symmetry.rs::refine_symmetric and the
// count and leaf guards of feature-forms/src/hierarchy.rs::subdivide.

namespace TedToolkit.Geometry;

/// <summary>The number of child strips in each chart direction of a selected cage face.</summary>
/// <param name="Face">The zero-based root face index.</param>
/// <param name="CountU">Number of strips along the first edge.</param>
/// <param name="CountV">Number of strips along the second edge.</param>
public readonly record struct FormFaceRefinement(int Face, int CountU, int CountV);

public sealed partial class FormCircularSymmetry3d
{
    /// <summary>Plans local U/V splits on a quad cage and all turned copies of the selected faces.</summary>
    /// <param name="cage">The bound cage, with one active root chart per oriented quad.</param>
    /// <param name="selection">One through 10,000 distinct root faces.</param>
    /// <param name="countU">A power of two from 1 to 16 along the first edge of each picked face.</param>
    /// <param name="countV">A power of two from 1 to 16 along the second edge of each picked face.</param>
    /// <param name="plan">One entry per affected face sorted by U count, V count and face index.
    /// Empty on refusal.</param>
    /// <returns>True when at least one count exceeds one and the complete request fits the root chart budget.</returns>
    /// <remarks>The chart starts at corner A, with U along AB and V along AD. Turned charts can exchange
    /// the axes. Overlapping requests take the larger count independently in each direction. The 10,000
    /// leaf slots include every original face, even the ones retired by this plan. Applying the plan,
    /// allocating evaluator grids and checking their separate subdivision limits belong to the refiner.</remarks>
    public bool TryPlanFaceRefinement(FormControlCage3d cage, ReadOnlySpan<int> selection,
        int countU, int countV, out FormFaceRefinement[] plan)
    {
        ArgumentNullException.ThrowIfNull(cage);
        plan = [];
        const int maximumSlots = 10_000;
        if (selection.IsEmpty || selection.Length > maximumSlots || !Allowed(countU) || !Allowed(countV) ||
            countU == 1 && countV == 1 || cage.Faces.Length > maximumSlots || cage.Faces.Length != _faceImages.Length ||
            !TryCreate(cage, Point, Direction, Sectors, _partners, out var bound) ||
            !bound._faceImages.AsSpan().SequenceEqual(_faceImages))
            return false;

        // Mark all authored IDs before expanding. A picked copy can also be
        // reached from another pick and must retain its own chart request.
        var counts = new (int U, int V)[_faceImages.Length];
        foreach (var face in selection)
        {
            if ((uint)face >= (uint)counts.Length || counts[face].U != 0)
                return false;
            counts[face] = (countU, countV);
        }
        foreach (var pick in selection)
        {
            var image = pick;
            var a = cage.Faces[pick].A;
            var b = cage.Faces[pick].B;
            for (var turn = 1; turn < Sectors; turn++)
            {
                image = _faceImages[image];
                a = _partners[a];
                b = _partners[b];
                var quad = cage.Faces[image];
                var alongU = IsSide(a, b, quad.A, quad.B) || IsSide(a, b, quad.C, quad.D);
                var (u, v) = alongU ? (countU, countV) : (countV, countU);
                ref var current = ref counts[image];
                current = (Math.Max(current.U, u), Math.Max(current.V, v));
            }
        }

        // The hierarchy appends the new leaves and retains the old slots.
        // Count merged edits only once, including a face mapped to itself.
        var slots = counts.Length;
        var result = new List<FormFaceRefinement>();
        for (var face = 0; face < counts.Length; face++)
        {
            var (u, v) = counts[face];
            if (u == 0)
                continue;
            slots += u * v;
            if (slots > maximumSlots)
                return false;
            result.Add(new(face, u, v));
        }
        plan = result.OrderBy(item => item.CountU).ThenBy(item => item.CountV).ThenBy(item => item.Face).ToArray();
        return true;

        static bool Allowed(int count) => count is 1 or 2 or 4 or 8 or 16;

        static bool IsSide(int a, int b, int x, int y) => a == x && b == y || b == x && a == y;
    }
}
