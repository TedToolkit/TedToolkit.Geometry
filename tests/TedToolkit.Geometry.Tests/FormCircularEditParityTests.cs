// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::circular_symmetry_drives_creases_extrusion_and_refinement_around_the_axis
// and the post-split slots of feature-forms/src/hierarchy.rs::subdivide on a square panel.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularEditParityTests
{
    [Test]
    public async Task Should_expand_the_stored_leaf_ids_using_all_visible_controls_including_the_T_junction()
    {
        var (turn, leaves, levels) = SplitPanel();
        // Root IDs 0..3 are retired. IDs 4..11 are the eight appended
        // leaves. The inner four expose a fifth control on a long side.
        await Assert.That(turn.TryExpandLogicalFaceSelection(leaves, levels, [9, 5, 9], out var inner)).IsTrue();
        await Assert.That(inner.SequenceEqual([5, 6, 9, 10])).IsTrue();
        await Assert.That(turn.TryExpandLogicalFaceSelection(leaves, levels, [11], out var outer)).IsTrue();
        await Assert.That(outer.SequenceEqual([4, 7, 8, 11])).IsTrue();
        await Assert.That(turn.TryExpandLogicalFaceSelection(leaves, levels, [9, 11], out var all)).IsTrue();
        await Assert.That(all.SequenceEqual(Enumerable.Range(4, 8))).IsTrue();
        await Assert.That(turn.TryExpandLogicalFaceSelection(leaves, levels, [], out var empty)).IsTrue();
        await Assert.That(empty.Length).IsEqualTo(0);

        // Losing just the exposed midpoint keeps all four leaf corners.
        // The asymmetric layout refuses an edit even on an unrelated orbit.
        leaves[6] = leaves[6] with { Boundary = leaves[6].Boundary.RemoveAt(1) };
        await Refuse(turn, leaves, levels, [8]);
    }

    [Test]
    public async Task Should_reorient_the_authored_axes_after_a_split_and_apply_the_tighter_counts_first()
    {
        var (turn, leaves, levels) = SplitPanel();
        await Assert.That(turn.TryPlanLogicalFaceRefinement(leaves, levels, [9], 4, 1, out var plan)).IsTrue();
        FormFaceRefinement[] wanted = [new(5, 1, 4), new(6, 1, 4), new(9, 4, 1), new(10, 4, 1)];
        await Assert.That(plan.SequenceEqual(wanted)).IsTrue();
        await Assert.That(turn.TryPlanLogicalFaceRefinement(leaves, levels, [6], 1, 4, out var rotated)).IsTrue();
        await Assert.That(rotated.SequenceEqual(plan)).IsTrue();
        await Assert.That(turn.TryPlanLogicalFaceRefinement(leaves, levels, [5, 9], 2, 4, out var combined)).IsTrue();
        await Assert.That(combined.SequenceEqual(new FormFaceRefinement[]
            { new(5, 4, 4), new(6, 4, 4), new(9, 4, 4), new(10, 4, 4) })).IsTrue();
        await Assert.That(turn.TryPlanLogicalFaceRefinement(leaves, levels, [9, 5], 2, 4, out var swapped)).IsTrue();
        await Assert.That(swapped.SequenceEqual(combined)).IsTrue();
        await Assert.That(leaves[0].Boundary.IsDefaultOrEmpty).IsTrue();

        // The first U edge is only eight units long. Counts along V may
        // still span a complete sixteen-unit interval on that same chart.
        await Refuse(turn, leaves, levels, [9], 16, 1);
        await Assert.That(turn.TryPlanLogicalFaceRefinement(leaves, levels, [9], 1, 16, out _)).IsTrue();
        leaves[9] = leaves[9] with { ExtentU = 6 };
        await Refuse(turn, leaves, levels, [9], 4, 1);
    }

    [Test]
    public async Task Should_reject_level_disagreements_hidden_boundary_controls_and_broken_saved_slots_atomically()
    {
        var (turn, leaves, levels) = SplitPanel();
        foreach (var id in new[] { -1, 0, 3, leaves.Length })
            await Refuse(turn, leaves, levels, [9, id]);
        await Refuse(turn, leaves, levels, []);
        await Refuse(turn, leaves, levels, [9, 9]);
        await Refuse(turn, leaves, levels, [9], 1, 1);
        await Refuse(turn, leaves, levels, [9], 3, 1);
        await Refuse(turn, leaves, levels[..^1], [9]);
        var level = (int[])levels.Clone();
        level[leaves[8].Corners!.Value.B] = 0;
        await Refuse(turn, leaves, level, [9]);
        await Assert.That(turn.TryExpandLogicalFaceSelection(leaves, level, [9], out _)).IsFalse();

        var control = leaves[9].Corners!.Value.B;
        foreach (var copy in turn.GetOrbit(control))
            level[copy] = -1;
        await Refuse(turn, leaves, level, [9]);
        foreach (var copy in turn.GetOrbit(control))
            level[copy] = 5;
        await Refuse(turn, leaves, level, [9]);

        var good = leaves[5];
        foreach (var bad in new[]
        {
            default(FormLogicalFaceChart), leaves[6], good with { Boundary = good.Boundary.Add(control) },
            good with { Boundary = good.Boundary.Add(levels.Length) },
            good with { Boundary = good.Boundary.Add(good.Boundary[0]) },
            good with { Corners = default(CageQuad) },
        })
        {
            leaves[5] = bad;
            await Refuse(turn, leaves, levels, [9]);
        }

        leaves[5] = good with { Corners = null };
        await Assert.That(turn.TryExpandLogicalFaceSelection(leaves, levels, [9], out var faces)).IsTrue();
        await Assert.That(faces.Length).IsEqualTo(4);
        await Refuse(turn, leaves, levels, [9]);
    }

    [Test]
    public async Task Should_reserve_all_children_after_the_retired_prefix_including_a_self_mapped_chart()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (1, 1, 1)), out var root))
            throw new InvalidOperationException("Expected an undivided panel.");
        var turn = Bind(root);
        var square = root.Faces[0];
        var levels = new int[4];
        var leaves = new FormLogicalFaceChart[10_000 - 16];
        var pick = leaves.Length - 1;
        leaves[pick] = new([square.A, square.B, square.C, square.D], square);
        await Assert.That(turn.TryPlanLogicalFaceRefinement(leaves, levels, [pick], 4, 1, out var ok)).IsTrue();
        await Assert.That(ok.Single()).IsEqualTo(new FormFaceRefinement(pick, 4, 4));
        Array.Resize(ref leaves, leaves.Length + 1);
        await Refuse(turn, leaves, levels, [pick], 4, 1);
    }

    private static async Task Refuse(FormCircularSymmetry3d turn, FormLogicalFaceChart[] leaves, int[] levels,
        int[] picks, int u = 2, int v = 1)
    {
        await Assert.That(turn.TryPlanLogicalFaceRefinement(leaves, levels, picks, u, v, out var plan)).IsFalse();
        await Assert.That(plan.Length).IsEqualTo(0);
    }

    private static (FormCircularSymmetry3d Turn, FormLogicalFaceChart[] Leaves, int[] Levels) SplitPanel()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (2, 2, 1)), out var root) ||
            !CatmullClarkSubdivision3d.TryRefine(root, out var child))
            throw new InvalidOperationException("Expected one evaluator split.");

        // Read IDs from the actual child faces, which start at the inherited
        // corner. The chart grid instead starts at the original face's A.
        var quads = child.Faces.Select(q => new CageQuad(q[0], q[1], q[2], q[3])).ToArray();
        var turn = Bind(new FormControlCage3d(child.Controls.AsSpan(), quads));
        var ids = new int[25];
        for (var face = 0; face < 4; face++)
        {
            var start = face % 2 * 2 + face / 2 * 10;
            var offsets = new[] { 0, 2, 12, 10 };
            for (var k = 0; k < 4; k++)
            {
                var corner = child.Faces[4 * face + k];
                ids[start + offsets[k]] = corner[0];
                ids[start + (offsets[k] + offsets[(k + 1) % 4]) / 2] = corner[1];
                ids[start + 6] = corner[2];
            }
        }

        var levels = new int[25];
        for (var i = 0; i < ids.Length; i++)
            levels[ids[i]] = ids[i] < root.Controls.Length ? 0 : 1;
        foreach (var hidden in new[] { 6, 8, 16, 18 })
            levels[ids[hidden]] = -1;

        // The first request [2,1] on root 0 splits roots 1 and 2 in V
        // before splitting roots 0 and 3 in U. Each pair appends low then high.
        FormLogicalFaceChart[] leaves =
        [
            default, default, default, default,
            Chart([2, 4, 9, 7], 16, 8), Chart([7, 9, 14, 12], 16, 8, 13, 3),
            Chart([10, 12, 17, 15], 16, 8, 11, 1), Chart([15, 17, 22, 20], 16, 8),
            Chart([0, 1, 11, 10], 8, 16), Chart([1, 2, 12, 11], 8, 16, 7, 2),
            Chart([12, 13, 23, 22], 8, 16, 17, 4), Chart([13, 14, 24, 23], 8, 16),
        ];
        return (turn, leaves, levels);

        FormLogicalFaceChart Chart(int[] cycle, int du, int dv, int middle = -1, int at = 0)
        {
            var rim = cycle.Select(id => ids[id]).ToImmutableArray();
            var corners = new CageQuad(rim[0], rim[1], rim[2], rim[3]);
            if (middle >= 0)
                rim = rim.Insert(at, ids[middle]);
            return new(rim, corners, du, dv);
        }
    }

    private static FormCircularSymmetry3d Bind(FormControlCage3d cage) =>
        FormCircularSymmetry3d.TryDerive(cage, default, new(0, 0, 1), 4, out var symmetry)
            ? symmetry : throw new InvalidOperationException("Missing evaluated quarter turn.");
}
