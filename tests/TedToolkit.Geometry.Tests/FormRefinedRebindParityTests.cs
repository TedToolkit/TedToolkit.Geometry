// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Mirrors the refinement step of engine/src/cmd/forms_prototype.rs:5105,
// feature-forms/src/symmetry.rs:376..393 and engine/src/forms_prototype/symmetry.rs::validate_layout.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRefinedRebindParityTests
{
    [Test]
    public async Task Should_recover_all_four_turned_cap_pairs_after_one_local_tube_edit()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Tube,
            new(new(40, 40, 30), (2, 2, 1), 20, 12), out var tube))
            throw new InvalidOperationException("Missing eight-sided tube.");
        var axis = Bind(tube);
        if (!axis.TryExpandCreaseSelection(tube, [new(0, 8)], [], 2, out var verticals, out _) ||
            !axis.TryPlanFaceRefinement(tube, [34], 2, 1, out var plan))
            throw new InvalidOperationException("Expected turned creases and annular splits.");
        var edges = verticals.Select(edge => new SubdivisionCrease(edge, 2)).ToArray();
        if (!tube.TryBuildLevelLayout(plan, out var layout, creases: edges))
            throw new InvalidOperationException("Missing turned cap charts.");
        var rebound = Rebind(axis, layout);
        await Assert.That(rebound.Partners.Length).IsEqualTo(192);
        await Assert.That(rebound.Partners.Length).IsEqualTo(layout.Evaluator.Controls.Length);
        await Assert.That(layout.Evaluator.Faces.Length).IsEqualTo(192);
        await Assert.That(layout.Evaluator.Creases.Length).IsEqualTo(8);
        await Assert.That(layout.Evaluator.Creases.All(c => c.Sharpness == 1)).IsTrue();
        await Assert.That(layout.Charts.Count(chart => !chart.Boundary.IsDefaultOrEmpty)).IsEqualTo(52);
        await Assert.That(rebound.TryExpandLogicalFaceSelection(layout.Charts.AsSpan(), layout.ControlLevels.AsSpan(),
            [48], out var leaves)).IsTrue();
        await Assert.That(leaves.SequenceEqual([48, 50, 52, 54])).IsTrue();
        await Assert.That(rebound.TryExpandLogicalFaceSelection(layout.Charts.AsSpan(), layout.ControlLevels.AsSpan(),
            [34], out _)).IsFalse();
        // Face points follow all inherited IDs and all evaluator edge stations.
        await Assert.That(rebound.GetOrbit(144 + 34).SequenceEqual([178, 182, 186, 190])).IsTrue();
        await Assert.That(axis.Partners.Length).IsEqualTo(48);
    }

    [Test]
    public async Task Should_distinguish_the_new_evaluator_face_cycles_from_the_active_logical_slots_and_rebind_again()
    {
        var panel = Sheet();
        var initial = Bind(panel);
        if (!initial.TryPlanFaceRefinement(panel, [0], 2, 1, out var plan))
            throw new InvalidOperationException("Expected turned root splits.");
        var net = Build(panel, plan);
        var edited = Rebind(initial, net);
        // Four children per parent and rotated corner positions 0, 1, 2, 3.
        await Assert.That(edited.TryExpandFaceSelection([0], out var faces)).IsTrue();
        await Assert.That(faces.SequenceEqual([0, 5, 11, 14])).IsTrue();
        await Assert.That(edited.GetOrbit(21).SequenceEqual([21, 22, 24, 23])).IsTrue();
        await Assert.That(edited.Partners.Length).IsEqualTo(25);
        await Assert.That(edited.TryPlanLogicalFaceRefinement(net.Charts.AsSpan(), net.ControlLevels.AsSpan(),
            [9], 4, 1, out var next)).IsTrue();
        await Assert.That(next.Select(e => e.Face).SequenceEqual([5, 6, 9, 10])).IsTrue();
        var deeper = Build(panel, [.. plan, .. next]);
        var rebound = Rebind(edited, deeper);
        await Assert.That(rebound.Partners.Length).IsEqualTo(289);
        await Assert.That(rebound.TryExpandLogicalFaceSelection(deeper.Charts.AsSpan(), deeper.ControlLevels.AsSpan(),
            [8], out var outer)).IsTrue();
        await Assert.That(outer.SequenceEqual([4, 7, 8, 11])).IsTrue();
        await Assert.That(rebound.GetOrbit(2).SequenceEqual([2])).IsTrue();
        await Assert.That(initial.Partners.Length).IsEqualTo(9);
    }

    [Test]
    public async Task Should_rediscover_stations_even_when_the_vertex_count_did_not_change()
    {
        var panel = Sheet();
        var turn = Bind(panel);
        var before = turn.Partners.ToArray();
        await Assert.That(before[0]).IsEqualTo(4);
        // Permute stations 0 and 1 and renumber the same oriented cycles.
        var points = panel.Controls.ToArray();
        (points[0], points[1]) = (points[1], points[0]);
        var faces = panel.Faces.ToArray();
        for (var f = 0; f < faces.Length; f++)
        {
            var (a, b, c, d) = faces[f];
            faces[f] = new(Swap(a), Swap(b), Swap(c), Swap(d));
        }
        var replacement = new FormControlCage3d(points, faces);
        var edited = Rebind(turn, Build(replacement, []));
        await Assert.That(edited.Partners[0]).IsEqualTo(Swap(before[1]));
        await Assert.That(edited.Partners[0]).IsNotEqualTo(before[0]);
        await Assert.That(edited.Point).IsEqualTo(turn.Point);
        await Assert.That(edited.Direction).IsEqualTo(turn.Direction);
        await Assert.That(edited.Sectors).IsEqualTo(turn.Sectors);
        await Assert.That(turn.Partners.SequenceEqual(before)).IsTrue();

        static int Swap(int i) => i switch { 0 => 1, 1 => 0, _ => i };
    }

    [Test]
    public async Task Should_refuse_asymmetric_charts_even_when_the_complete_evaluator_admits_a_quarter_turn()
    {
        var panel = Sheet();
        var turn = Bind(panel);
        var asymmetric = Build(panel, [new(0, 2, 2)]);
        var complete = Build(panel, [new(0, 2, 2), new(1, 2, 2), new(2, 2, 2), new(3, 2, 2)]);
        await Assert.That(complete.Evaluator.Controls.SequenceEqual(asymmetric.Evaluator.Controls)).IsTrue();
        await Assert.That(complete.Evaluator.Faces.SelectMany(face => face)
            .SequenceEqual(asymmetric.Evaluator.Faces.SelectMany(face => face))).IsTrue();
        await Assert.That(turn.TryRebindRefined(asymmetric, out var refused)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(turn.TryRebindRefined(complete, out _)).IsTrue();
        await Assert.That(turn.TryRebindRefined(Build(panel, [], deleted: [0]), out _)).IsFalse();

        var hidden = complete.ControlLevels.SetItem(0, -1);
        await Assert.That(turn.TryRebindRefined(complete with { ControlLevels = hidden }, out _)).IsFalse();
        var changed = complete.ControlLevels.SetItem(0, 1);
        await Assert.That(turn.TryRebindRefined(complete with { ControlLevels = changed }, out _)).IsFalse();
        await Assert.That(turn.TryRebindRefined(complete with { Charts = [] }, out _)).IsFalse();
    }

    [Test]
    public async Task Should_require_exactly_the_same_terminal_sharpness_on_every_copy()
    {
        var panel = Sheet();
        var turn = Bind(panel);
        if (!turn.TryPlanFaceRefinement(panel, [0], 2, 1, out var plan))
            throw new InvalidOperationException("Expected symmetric charts.");
        var flat = Build(panel, plan);
        var edge = new CageEdge(flat.Evaluator.Faces[0][0], flat.Evaluator.Faces[0][1]);
        // The endpoint and edge overrides are authored only at the final
        // depth. They leave the cage coordinates exactly as they were.
        var corner = Build(panel, plan, [default, new(Sharpness: new(Corners: [new(0, 2.5)]))]);
        var sharp = Build(panel, plan, [default, new(Sharpness: new([new(edge, 2.5)]))]);
        await Assert.That(sharp.Evaluator.Controls.SequenceEqual(flat.Evaluator.Controls)).IsTrue();
        await Assert.That(corner.Evaluator.Controls.SequenceEqual(flat.Evaluator.Controls)).IsTrue();
        await Assert.That(turn.TryRebindRefined(sharp, out _)).IsFalse();
        await Assert.That(turn.TryRebindRefined(corner, out _)).IsFalse();

        var binding = Rebind(turn, flat);
        var orbit = binding.GetOrbit(0);
        var ends = binding.GetOrbit(edge.End);
        var edges = orbit.Select((id, i) => new SubdivisionCrease(new(ends[i], id), 2.5)).ToArray();
        var pinned = orbit.Select(id => new FormCornerCrease(id, 2.5)).ToArray();
        var exact = Build(panel, plan, [default, new(Sharpness: new([.. edges], [.. pinned]))]);
        await Assert.That(turn.TryRebindRefined(exact, out _)).IsTrue();
        pinned[^1] = new(orbit[^1], Math.BitIncrement(2.5));
        var uneven = Build(panel, plan, [default, new(Sharpness: new([.. edges], [.. pinned]))]);
        await Assert.That(turn.TryRebindRefined(uneven, out _)).IsFalse();
    }

    [Test]
    public async Task Should_use_the_saved_rotation_tolerance_and_publish_nothing_after_a_failed_replay()
    {
        var panel = Sheet();
        var turn = Bind(panel);
        var within = Build(panel, [], [new([new(0, new(0, 0, 1.5e-6))])]);
        var outside = Build(panel, [], [new([new(0, new(0, 0, 2.5e-6))])]);
        await Assert.That(turn.TryRebindRefined(within, out _)).IsTrue();
        await Assert.That(turn.TryRebindRefined(outside, out var refused)).IsFalse();
        await Assert.That(refused).IsNull();
        var net = within.Evaluator;
        var folded = net.Controls.SetItem(1, net.Controls[0]);
        await Assert.That(turn.TryRebindRefined(within with { Evaluator = net with { Controls = folded } }, out _)).IsFalse();
        var flipped = net.Faces.SetItem(0, [0, 3, 2, 1]);
        await Assert.That(turn.TryRebindRefined(within with { Evaluator = net with { Faces = flipped } }, out _)).IsFalse();
        await Assert.That(turn.TryRebindRefined(within with { Evaluator = net with { Faces = [[0, 1, 2]] } }, out _)).IsFalse();
        await Assert.That(() => turn.TryRebindRefined(within, out _, new(true))).Throws<OperationCanceledException>();
    }

    private static FormControlCage3d Sheet() =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (2, 2, 1)), out var panel)
            ? panel : throw new InvalidOperationException("Missing panel.");

    private static FormCircularSymmetry3d Bind(FormControlCage3d cage) =>
        FormCircularSymmetry3d.TryDerive(cage, new(0, 0, 17), new(0, 0, 2), 4, out var turn)
            ? turn : throw new InvalidOperationException("Expected a four-sector cage.");

    private static FormLevelLayout Build(FormControlCage3d cage, FormFaceRefinement[] plan,
        FormCageLevel[]? levels = null, int[]? deleted = null) =>
        cage.TryBuildLevelLayout(plan, out var net, deleted, levels)
            ? net : throw new InvalidOperationException("Missing candidate layout.");

    private static FormCircularSymmetry3d Rebind(FormCircularSymmetry3d turn, FormLevelLayout net) =>
        turn.TryRebindRefined(net, out var rebound) ? rebound : throw new InvalidOperationException("No matching symmetry.");
}
