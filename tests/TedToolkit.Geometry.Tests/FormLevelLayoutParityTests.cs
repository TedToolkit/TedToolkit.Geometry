// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-forms/src/hierarchy.rs::{raw_layout,level_faces},
// smooth.rs::{a_control_of_a_coarser_level_steps_toward_the_controls_of_its_level,
// deleted_faces_of_a_refined_form_leave_a_rim} and engine/src/forms_prototype/symmetry.rs::refine_symmetric.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormLevelLayoutParityTests
{
    [Test]
    public async Task Should_resolve_a_shared_junction_by_vertex_identity_and_keep_slot_and_child_orders_distinct()
    {
        var strip = new FormControlCage3d(
            [new(0, 0, 0), new(1, 0, 0), new(2, 0, 0), new(0, 1, 0), new(1, 1, 0), new(2, 1, 0)],
            [new(0, 1, 4, 3), new(1, 2, 5, 4)]);
        // The left face alone is divided. The right one exposes its west
        // midpoint, though its four authored corners are still the originals.
        var layout = Build(strip, [new(0, 2, 2)]);
        await Assert.That(layout.Charts.Length).IsEqualTo(6);
        await Assert.That(layout.Charts[0].Boundary.IsDefaultOrEmpty).IsTrue();
        await Assert.That(layout.Charts[1].Boundary.SequenceEqual([1, 2, 5, 4, 7])).IsTrue();
        await Assert.That(layout.Charts[1].Corners).IsEqualTo((CageQuad?)new CageQuad(1, 2, 5, 4));
        await Assert.That(layout.Charts[4].Boundary.SequenceEqual([9, 13, 8, 3])).IsTrue();
        await Assert.That(layout.Charts[5].Boundary.SequenceEqual([13, 7, 4, 8])).IsTrue();
        await Assert.That(layout.Owners.SequenceEqual(new int?[] { 2, 3, 5, 4, 1, 1, 1, 1 })).IsTrue();
        await Assert.That(layout.ControlLevels.SequenceEqual([0, 0, 0, 0, 0, 0, 1, 1, 1, 1, -1, -1, -1, 1, -1])).IsTrue();
        await Assert.That(layout.Paths[(1, 2)].SequenceEqual([1, 10, 2])).IsTrue();
        await Assert.That(layout.Paths.ContainsKey((1, 4))).IsFalse();
        await Assert.That(layout.Skin.Faces.Length).IsEqualTo(5);
        await Assert.That(layout.Levels[1].Faces.Length).IsEqualTo(8);
        await Assert.That(layout.Levels[1].FirstSteps!.Count).IsEqualTo(0);
        await Assert.That(layout.Levels[0].FirstSteps![new(4, 1)]).IsEqualTo(7);

        // Removing the two bordering children retires the T control. The
        // surviving face still crosses it in the full evaluator.
        var cut = Build(strip, [new(0, 2, 2)], [3, 5]);
        await Assert.That(cut.Charts[1].Boundary.SequenceEqual([1, 2, 5, 4])).IsTrue();
        await Assert.That(cut.ControlLevels[7]).IsEqualTo(-1);
        await Assert.That(cut.Paths[(1, 4)].SequenceEqual([1, 7, 4])).IsTrue();
        await Assert.That(cut.Owners.SequenceEqual(new int?[] { 2, null, null, 4, 1, 1, 1, 1 })).IsTrue();
        await Assert.That(cut.Evaluator.Controls.SequenceEqual(layout.Evaluator.Controls)).IsTrue();
    }

    [Test]
    public async Task Should_walk_the_hidden_edge_path_from_opposite_ends_in_the_terminal_mesh()
    {
        var layout = Build(Square(), [new(0, 1, 2), new(2, 1, 2)]);
        // Four original corners, four edge points and vertex 8 at the centre.
        // Child 0's outgoing edge is indexed 9 on the next step. Child 1's
        // last edge (4,1) supplies the other end's first step, indexed 15.
        await Assert.That(layout.Paths[(0, 1)].SequenceEqual([0, 9, 4, 15, 1])).IsTrue();
        await Assert.That(layout.ControlLevels[4]).IsEqualTo(-1);
        await Assert.That(layout.ControlLevels[9]).IsEqualTo(-1);
        await Assert.That(layout.ControlLevels[8]).IsEqualTo(-1);
        await Assert.That(layout.Levels[0].FirstSteps![new(0, 1)]).IsEqualTo(9);
        await Assert.That(layout.Levels[0].FirstSteps![new(1, 0)]).IsEqualTo(15);
        await Assert.That(layout.Skin.FirstSteps![new(0, 1)]).IsEqualTo(9);
        await Assert.That(layout.Skin.FirstSteps![new(1, 0)]).IsEqualTo(15);
        await Assert.That(layout.Levels[1].FirstSteps![new(0, 4)]).IsEqualTo(9);
        await Assert.That(layout.Levels[1].FirstSteps![new(1, 4)]).IsEqualTo(15);
        await Assert.That(layout.Charts[2].Boundary.IsDefaultOrEmpty).IsTrue();
        await Assert.That(layout.Owners.Count(owner => owner == 1)).IsEqualTo(8);
        await Assert.That(layout.Owners.Count(owner => owner == 3)).IsEqualTo(4);
        await Assert.That(layout.Owners.Count(owner => owner == 4)).IsEqualTo(4);
        await Assert.That(layout.Charts[4].ExtentV).IsEqualTo(4);
        await Assert.That(layout.Charts[4].ExtentU).IsEqualTo(16);
    }

    [Test]
    public async Task Should_carry_the_authored_quarter_turn_plan_into_the_next_round_without_reassigning_ids()
    {
        var panel = Panel(2);
        if (!FormCircularSymmetry3d.TryDerive(panel, default, new(0, 0, 1), 4, out var root) ||
            !root.TryPlanFaceRefinement(panel, [0], 2, 1, out var plan))
            throw new InvalidOperationException("Expected a quarter-turn split plan.");
        var net = Build(panel, plan);
        var faces = net.Evaluator.Faces.Select(f => new CageQuad(f[0], f[1], f[2], f[3])).ToArray();
        var evaluated = new FormControlCage3d(net.Evaluator.Controls.AsSpan(), faces);
        if (!FormCircularSymmetry3d.TryDerive(evaluated, default, new(0, 0, 1), 4, out var turn))
            throw new InvalidOperationException("The visible and hidden controls must have images.");
        await Assert.That(net.Charts.Length).IsEqualTo(12);
        // Of the 25 evaluator points, only the 9 base controls and the
        // 8 endpoints of the four new seams occur as active chart corners.
        // The other four edge stations and all four face centres are hidden.
        var corners = net.Charts.Where(chart => chart.Corners.HasValue)
            .SelectMany(chart => Enumerable.Range(0, 4).Select(i => chart.Corners!.Value[i])).ToHashSet();
        await Assert.That(net.Charts.Count(chart => !chart.Boundary.IsDefaultOrEmpty)).IsEqualTo(8);
        await Assert.That(corners.Count).IsEqualTo(17);
        await Assert.That(net.ControlLevels.Count(i => i == -1)).IsEqualTo(8);
        await Assert.That(net.ControlLevels.Count(i => i == 1)).IsEqualTo(8);
        await Assert.That(Enumerable.Range(0, 25).All(i => (net.ControlLevels[i] >= 0) == corners.Contains(i))).IsTrue();
        await Assert.That(net.ControlLevels.Count(i => i == 0)).IsEqualTo(9);
        await Assert.That(net.Charts[9].Boundary.Length).IsEqualTo(5);
        await Assert.That(turn.TryExpandLogicalFaceSelection(net.Charts.AsSpan(), net.ControlLevels.AsSpan(),
            [9, 5, 9], out var inner)).IsTrue();
        await Assert.That(inner.SequenceEqual([5, 6, 9, 10])).IsTrue();
        await Assert.That(turn.TryPlanLogicalFaceRefinement(net.Charts.AsSpan(), net.ControlLevels.AsSpan(),
            [9], 4, 1, out var next)).IsTrue();
        FormFaceRefinement[] expected = [new(5, 1, 4), new(6, 1, 4), new(9, 4, 1), new(10, 4, 1)];
        await Assert.That(next.SequenceEqual(expected)).IsTrue();
        var again = Build(panel, [.. plan, .. next]);
        await Assert.That(again.Charts.Length).IsEqualTo(28);
        await Assert.That(again.Levels.Length).IsEqualTo(4);
        await Assert.That(again.Charts[9].Boundary.IsDefaultOrEmpty).IsTrue();
        await Assert.That(again.Charts[8].Boundary.SequenceEqual(net.Charts[8].Boundary)).IsTrue();
    }

    [Test]
    public async Task Should_retain_the_material_of_a_partly_deleted_base_face_and_slide_only_along_the_actual_rim()
    {
        var panel = Panel(4);
        var root = RootAt(panel, -10, -10);
        var raised = Build(panel, [new(root, 2, 2)]);
        var middle = raised.Charts[16].Corners!.Value.C;
        var centre = panel.Faces[root].C;
        FormCageLevel[] edits = [new([new(centre, new(0, 0, 3.2))]), default];
        var bump = Build(panel, [new(root, 2, 2)], levels: edits);
        await Assert.That(Smooth(bump, centre).Single().Position.Z).IsEqualTo(.3).Within(1e-12);
        // Remove the upper row of that split face. The remaining two cells
        // support the parent. The missing row contributes a new rim.
        var hole = Build(panel, [new(root, 2, 2)], [18, 19],
            [default, new([new(middle, new(1, 0, 2)), new(centre, new(1.6, 0, 0))])]);
        await Assert.That(hole.ControlLevels[middle]).IsEqualTo(1);
        await Assert.That(hole.ControlLevels[centre]).IsEqualTo(0);
        await Assert.That(hole.Levels[0].Faces.Length).IsEqualTo(16);
        await Assert.That(hole.Levels[1].Faces.Length).IsEqualTo(62);
        await Assert.That(hole.Owners.Count(id => id is null)).IsEqualTo(2);
        var moved = Smooth(hole, middle).Single();
        var kept = (1 + Math.Sqrt(.5)) / 2;
        await Assert.That(moved.Position.OffsetFrom(new(-10 + 6 * kept, -5, 2 * kept)).Length).IsLessThan(1e-9);
        await Assert.That(Smooth(hole, centre).Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_match_an_old_rim_through_three_stations_and_hold_the_point_after_a_turn_into_a_hole()
    {
        var sheet = Panel(4);
        var root = RootAt(sheet, 0, -20);
        var end = sheet.Faces[root].A;
        FormCageLevel[] edits = [new([new(end, new(-2, 0, 0))]), default];
        FormFaceRefinement first = new(root, 2, 2);
        var whole = Build(sheet, [first], levels: edits);
        await Assert.That(Smooth(whole, end).Length).IsEqualTo(1);
        var broken = Build(sheet, [first], [16], edits);
        await Assert.That(Smooth(broken, end).Length).IsEqualTo(0);
        var deeper = Build(sheet, [first, new(19, 2, 2)], levels: [.. edits, default]);
        await Assert.That(Smooth(deeper, end).Length).IsEqualTo(1);
        // The base rim A→B has three stations. Its visible midpoint is the
        // junction of slots 16 and 17, so the skin walks two shorter paths.
        var far = sheet.Faces[root].B;
        var mid = deeper.Charts[16].Corners!.Value.B;
        var firstStep = deeper.Evaluator.Faces[16 * root][1];
        var lastStep = deeper.Evaluator.Faces[16 * root + 4][3];
        await Assert.That(deeper.Charts[16].Corners!.Value.A).IsEqualTo(end);
        await Assert.That(deeper.Charts[17].Corners!.Value.A).IsEqualTo(mid);
        await Assert.That(deeper.Charts[17].Corners!.Value.B).IsEqualTo(far);
        await Assert.That(deeper.ControlLevels[mid]).IsEqualTo(1);
        await Assert.That(deeper.ControlLevels[firstStep]).IsEqualTo(-1);
        await Assert.That(deeper.ControlLevels[lastStep]).IsEqualTo(-1);
        await Assert.That(deeper.Levels[0].FirstSteps![new(end, far)]).IsEqualTo(firstStep);
        await Assert.That(deeper.Levels[0].FirstSteps![new(far, end)]).IsEqualTo(lastStep);
        await Assert.That(deeper.Skin.FirstSteps!.ContainsKey(new(end, far))).IsFalse();
        await Assert.That(deeper.Skin.FirstSteps![new(end, mid)]).IsEqualTo(firstStep);
        await Assert.That(deeper.Skin.FirstSteps![new(far, mid)]).IsEqualTo(lastStep);
    }

    [Test]
    public async Task Should_enforce_chart_slot_and_uniform_evaluation_budgets_and_publish_nothing_on_refusal()
    {
        var panel = Square();
        await Refuse([new(0, 1, 1)]);
        await Refuse([new(0, 3, 2)]);
        await Refuse([new(0, 16, 1), new(1, 2, 1)]);
        await Refuse([new(0, 1, 2), new(0, 2, 1)]);
        await Refuse([new(-1, 2, 1)]);
        await Refuse([new(0, 2, 2)], [0]);
        await Refuse([new(0, 2, 2)], [1, 1]);
        await Refuse([new(0, 2, 2)], [5]);
        await Refuse([new(0, 2, 2)], [1, 2, 3, 4]);
        await Assert.That(panel.TryBuildLevelLayout([new(0, 2, 2)], out _, levels: [default])).IsFalse();
        await Assert.That(() => panel.TryBuildLevelLayout([], out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
        var full = Build(panel, [new(0, 16, 16)]);
        await Assert.That(full.Charts.Length).IsEqualTo(257);
        await Assert.That(full.Evaluator.Controls.Length).IsEqualTo(289);
        await Assert.That(full.ControlLevels.Count(level => level == 4)).IsEqualTo(208);

        var wide = Panel(12);
        await Assert.That(wide.TryBuildLevelLayout([new(0, 16, 1)], out _)).IsFalse();
        var many = Enumerable.Repeat(new CageQuad(0, 1, 2, 3), 10_000).ToArray();
        var packed = new FormControlCage3d(panel.Controls, many);
        await Assert.That(packed.TryBuildLevelLayout([new(0, 1, 2)], out _)).IsFalse();

        async Task Refuse(FormFaceRefinement[] plan, int[]? removed = null)
        {
            var accepted = panel.TryBuildLevelLayout(plan, out var layout, removed);
            await Assert.That(accepted).IsFalse();
            await Assert.That(layout).IsNull();
        }
    }

    private static FormControlMove[] Smooth(FormLevelLayout layout, int index)
    {
        var grouped = layout.Levels.Select((net, level) => new FormCageSmoothSelection(net,
            layout.ControlLevels[index] == level ? [new(index, 1)] : [])).ToArray();
        if (!FormControlCage3d.TrySmoothRefinedControls(layout.Evaluator.Controls.AsSpan(), layout.Skin, grouped,
                FormCageSmoothing.Smooth, 1, 1, out var moved))
            throw new InvalidOperationException("Expected a valid smooth request.");
        return moved;
    }

    private static FormLevelLayout Build(FormControlCage3d root, FormFaceRefinement[] plan,
        int[]? deleted = null, FormCageLevel[]? levels = null) =>
        root.TryBuildLevelLayout(plan, out var layout, deleted, levels)
            ? layout : throw new InvalidOperationException("Expected a valid local layout.");

    private static FormControlCage3d Panel(int spans)
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (spans, spans, 1)), out var panel))
            throw new InvalidOperationException("Missing panel.");
        return panel;
    }

    private static int RootAt(FormControlCage3d cage, double x, double y)
    {
        for (var i = 0; i < cage.Faces.Length; i++)
        {
            var point = cage.Controls[cage.Faces[i].A];
            if (point.X == x && point.Y == y)
                return i;
        }
        throw new InvalidOperationException("Missing root patch.");
    }

    private static FormControlCage3d Square() =>
        new([new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [new(0, 1, 2, 3)]);
}
