// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/freeze_tests.rs::{freeze_requests_and_saved_frozen_points_are_checked,
// mirror_partners_freeze_and_unfreeze_together,turned_copies_freeze_and_unfreeze_together,
// refine_of_a_curved_cage_keeps_the_surface_and_the_frozen_points,
// edits_that_renumber_points_carry_the_frozen_ones_along,the_fixed_rim_of_a_form_surface_is_left_out}.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRefinedHoldParityTests
{
    [Test]
    public async Task Should_pick_the_live_logical_cycle_including_a_junction_and_ignore_hidden_evaluator_stations()
    {
        var panel = Grid();
        var history = new FormRefinedHistory([new(0, 2, 2)]);
        var net = Read(panel, history);
        var edge = net.Evaluator.Faces[1][1];
        var middle = net.Evaluator.Faces[0][2];
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out var picked, faces: [1])).IsTrue();
        await Assert.That(picked.SequenceEqual(new[] { 1, 2, 4, 5, edge })).IsTrue();

        // A face sees the junction. An edge request only names the two
        // supplied endpoints. Repeated picks coalesce as a sorted set.
        await Assert.That(panel.TrySetRefinedHolds(history, picked, false, out var released,
            vertices: [2, 2], edges: [new(4, 1), new(1, 4)])).IsTrue();
        await Assert.That(released.SequenceEqual([5, edge])).IsTrue();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out var extra,
            vertices: [middle], edges: [new(0, 8)])).IsTrue();
        await Assert.That(extra.SequenceEqual([0, 8, middle])).IsTrue();

        await Assert.That(panel.TrySetRefinedHolds(history, extra, true, out var full, all: true)).IsTrue();
        await Assert.That(full.Length).IsEqualTo(14);
        await Assert.That(full.All(id => net.ControlLevels[id] >= 0)).IsTrue();
        await Assert.That(panel.TrySetRefinedHolds(history, full, false, out var clear, all: true)).IsTrue();
        await Assert.That(clear.Length).IsEqualTo(0);
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, faces: [0])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, vertices: [net.ControlLevels.IndexOf(-1)])).IsFalse();
        var cut = history with { DeletedFaces = [5, 7] };
        await Assert.That(panel.TrySetRefinedHolds(cut, [], true, out _, vertices: [edge])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(cut, [], true, out _, faces: [5])).IsFalse();
    }

    [Test]
    public async Task Should_freeze_and_thaw_a_mirror_pair_or_an_entire_turn_from_any_copy()
    {
        var panel = Grid();
        FormRefinedHistory current = new();
        int[] partners = [2, 1, 0, 5, 4, 3, 8, 7, 6];
        await Assert.That(panel.TrySetRefinedHolds(current, [4], true, out var picked,
            vertices: [5], mirrorPartners: partners)).IsTrue();
        await Assert.That(picked.SequenceEqual([3, 4, 5])).IsTrue();
        await Assert.That(panel.TrySetRefinedHolds(current, picked, false, out var free,
            vertices: [3], mirrorPartners: partners)).IsTrue();
        await Assert.That(free.SequenceEqual([4])).IsTrue();
        await Assert.That(panel.TrySetRefinedHolds(current, [5], true, out _, vertices: [4],
            mirrorPartners: partners)).IsFalse();

        var turn = Bind(panel);
        await Assert.That(panel.TrySetRefinedHolds(current, [], true, out var ring,
            vertices: [5], symmetry: turn)).IsTrue();
        await Assert.That(ring.SequenceEqual([1, 3, 5, 7])).IsTrue();
        await Assert.That(panel.TrySetRefinedHolds(current, ring, false, out var thawed,
            vertices: [3], symmetry: turn)).IsTrue();
        await Assert.That(thawed.Length).IsEqualTo(0);
        await Assert.That(panel.TrySetRefinedHolds(current, [1, 3, 5], true, out _, all: true, symmetry: turn)).IsFalse();

        // A newly installed turn closes the old set only after the old
        // stations have passed the shape check.
        await Assert.That(panel.TryTransferRefinedHolds(current, panel, current, [5], out var extended,
            symmetry: turn)).IsTrue();
        await Assert.That(extended.SequenceEqual(ring)).IsTrue();
        await Assert.That(panel.TryTransferRefinedHolds(current, panel, current, [5], out var mirrored,
            mirrorPartners: partners)).IsTrue();
        await Assert.That(mirrored.SequenceEqual([3, 5])).IsTrue();
    }

    [Test]
    public async Task Should_ignore_the_fixed_profile_rim_and_feed_the_remaining_holds_into_a_refined_drag()
    {
        var panel = Grid();
        int[] rim = [0, 1, 2, 3, 5, 6, 7, 8];
        await Assert.That(panel.TrySetRefinedHolds(new(), [], true, out _, vertices: [1], fixedBoundary: rim)).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(new(), [], true, out var interior, all: true, fixedBoundary: rim)).IsTrue();
        await Assert.That(interior.SequenceEqual([4])).IsTrue();
        await Assert.That(panel.TrySetRefinedHolds(new(), [], true, out var mixed, faces: [1], fixedBoundary: rim)).IsTrue();
        await Assert.That(mixed.SequenceEqual(interior)).IsTrue();

        var history = new FormRefinedHistory([new(0, 2, 2)]);
        var layout = Read(panel, history);
        var corner = panel.Faces[0].D;
        var fine = layout.Evaluator.Faces[3][1];
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out var frozen, vertices: [fine])).IsTrue();
        var target = layout.Evaluator.Controls[corner].Along(new(0, 0, 1), 3);
        await Assert.That(panel.TryFitRefinedPoints([default, default], layout.ControlLevels.AsSpan(),
            [new(fine, default), new(corner, target)], 0, false, out var held, frozen)).IsTrue();
        await Assert.That(held[0].Details.Single().Offset.Z).IsEqualTo(4d).Within(1e-10);
        await Assert.That(held[1].Details.Single().Offset.Z).IsEqualTo(-2d).Within(1e-10);
        await Assert.That(panel.TryTransferRefinedHolds(history, panel, history with { Levels = held },
            frozen, out var kept)).IsTrue();
        await Assert.That(kept.SequenceEqual(frozen)).IsTrue();
        await Assert.That(panel.TryFitRefinedPoints([default, default], layout.ControlLevels.AsSpan(),
            [new(corner, target)], 0, false, out var carried)).IsTrue();
        await Assert.That(panel.TryTransferRefinedHolds(history, panel, history with { Levels = carried },
            frozen, out var rejected)).IsFalse();
        await Assert.That(rejected.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_compare_a_curved_refinement_at_its_common_depth_and_respect_the_final_visibility()
    {
        var panel = Grid();
        FormCageLevel level = new([new(4, new(0, 0, 4))]);
        var lifted = new FormRefinedHistory(Levels: [level]);
        var fine = new FormRefinedHistory([new(0, 2, 2)], [level, default]);
        var cage = Read(panel, fine);
        // The correct comparison is at depth zero, where the lifted centre
        // is still 4. At depth one it has come down by 1.75 to 2.25.
        await Assert.That(cage.Evaluator.Controls[4].Z).IsEqualTo(2.25).Within(1e-11);
        await Assert.That(panel.TryTransferRefinedHolds(lifted, panel, fine, [4, 3], out var held)).IsTrue();
        await Assert.That(held.SequenceEqual([3, 4])).IsTrue();
        await Assert.That(panel.TryTransferRefinedHolds(fine, panel, lifted, held, out var back)).IsTrue();
        await Assert.That(back.SequenceEqual(held)).IsTrue();
        var identity = Enumerable.Range(0, 9).ToArray();
        await Assert.That(panel.TryTransferRefinedHolds(lifted, panel, fine, [4], out _, identity)).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(lifted, panel, fine with { Levels = [] }, [4], out _)).IsFalse();
        var middle = cage.Evaluator.Faces[0][2];
        await Assert.That(panel.TryTransferRefinedHolds(fine, panel, lifted, [middle], out _)).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(fine, panel, fine with { DeletedFaces = [4, 5, 6, 7] },
            [middle], out _)).IsFalse();
    }

    [Test]
    public async Task Should_remap_after_losing_a_corner_and_use_the_inclusive_station_distance()
    {
        var panel = Grid();
        FormRefinedHistory current = new();
        var trimmed = new FormControlCage3d(panel.Controls[1..], [new(0, 1, 4, 3), new(2, 3, 6, 5), new(3, 4, 7, 6)]);
        int[] map = [-1, 0, 1, 2, 3, 4, 5, 6, 7];
        await Assert.That(panel.TryTransferRefinedHolds(current, trimmed, current, [8], out var kept, map)).IsTrue();
        await Assert.That(kept.SequenceEqual([7])).IsTrue();
        await Assert.That(panel.TryTransferRefinedHolds(current, trimmed, current, [8, 0], out var removed, map)).IsFalse();
        await Assert.That(removed.Length).IsEqualTo(0);
        await Assert.That(panel.TryTransferRefinedHolds(current, trimmed, current, [8], out _)).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(current, panel, new(DeletedFaces: [0]), [0], out _)).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(current, panel, new(DeletedFaces: [0]), [8], out _)).IsTrue();
        await Assert.That(panel.TryTransferRefinedHolds(current, panel, current, [8], out _, fixedBoundary: [8])).IsFalse();

        await Assert.That(panel.TryTransferRefinedHolds(current, panel, Lift(1e-6), [4], out _)).IsTrue();
        await Assert.That(panel.TryTransferRefinedHolds(current, panel, Lift(Math.BitIncrement(1e-6)), [4], out _)).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(current, panel, Lift(8e-7, 8e-7), [4], out _)).IsFalse();

        static FormRefinedHistory Lift(double z, double y = 0) => new(Levels: [new([new(4, new(0, y, z))])]);
    }

    [Test]
    public async Task Should_refuse_malformed_and_excessive_inputs_before_returning_any_holds()
    {
        var panel = Grid();
        FormRefinedHistory history = new();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _)).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, vertices: [4], all: true)).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, vertices: [-1])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, faces: [4])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, edges: [new(4, 9)])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, vertices: new int[10])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, edges: new CageEdge[37])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, faces: new int[5])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [4, 4], true, out _, vertices: [4])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, all: true, mirrorPartners: [1, 1])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, all: true,
            mirrorPartners: [1, 1, 2, 3, 4, 5, 6, 7, 8])).IsFalse();
        await Assert.That(panel.TrySetRefinedHolds(history, [], true, out _, all: true,
            mirrorPartners: [2, 1, 0, 5, 4, 3, 8, 7, 6], symmetry: Bind(panel))).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(history, panel, history, [3], out _, [0])).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(history, panel, history, [3], out _, new int[12])).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(history, panel, history, [3], out _,
            [0, 1, 2, 3, 4, 5, 6, 7, 9])).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(history, panel, history, [3], out _,
            [0, 1, 2, 3, -2, 5, 6, 7, 8])).IsFalse();
        await Assert.That(panel.TryTransferRefinedHolds(history, panel, new([new(0, 3, 1)]), [3], out _)).IsFalse();
        await Assert.That(() => panel.TrySetRefinedHolds(history, [], true, out _, all: true,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(() => panel.TryTransferRefinedHolds(history, panel, history, [3], out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static FormLevelLayout Read(FormControlCage3d cage, FormRefinedHistory history) =>
        cage.TryBuildLevelLayout(history.Splits.AsSpan(), out var layout, history.DeletedFaces.AsSpan(),
            history.Levels.AsSpan(), history.Creases.AsSpan(), history.CornerSharpness.AsSpan())
            ? layout : throw new InvalidOperationException("Expected valid local face slots.");

    private static FormControlCage3d Grid() =>
        new([new(-5, -5, 0), new(0, -5, 0), new(5, -5, 0),
             new(-5, 0, 0), default, new(5, 0, 0),
             new(-5, 5, 0), new(0, 5, 0), new(5, 5, 0)],
            [new(0, 1, 4, 3), new(1, 2, 5, 4), new(3, 4, 7, 6), new(4, 5, 8, 7)]);

    private static FormCircularSymmetry3d Bind(FormControlCage3d panel) =>
        FormCircularSymmetry3d.TryDerive(panel, default, new(0, 0, 1), 4, out var turn)
            ? turn : throw new InvalidOperationException("Expected a quarter turn.");
}
