// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/freeze_tests.rs::refined_drags_hold_the_frozen_controls_they_would_carry_along.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRefinedResponseParityTests
{
    [Test]
    public async Task Should_keep_a_refined_control_in_cage_space_during_two_limit_drags()
    {
        var root = Sheet();
        FormCageLevel[] original = [default, default];
        var start = Replay(root, original);
        // freeze_tests chooses a maximum coupling. The four boundary
        // corners are equivalent here, so fix the first for a stable ID.
        var corner = root.Faces[0].A;
        var partner = start.Faces[0][1];
        var birth = Birth(root, start);
        var current = Limits(start)[corner];
        var next = current.Along(new(0, 0, 1), 1);
        await Assert.That(root.TryFitRefinedPoints(original, birth, [new(corner, next)], 1, true, out var free)).IsTrue();
        var drifting = Replay(root, free.ToArray());
        await Assert.That(drifting.Controls[partner].Z).IsEqualTo(.75).Within(1e-10);

        var edits = original;
        foreach (var z in new[] { 1d, 2d })
        {
            var target = new Point3d(current.X, current.Y, z);
            await Assert.That(root.TryFitRefinedPoints(edits, birth, [new(corner, target)], 1, true,
                out var changed, frozen: [partner])).IsTrue();
            edits = changed.ToArray();
            var after = Replay(root, edits);
            await Assert.That(Limits(after)[corner].OffsetFrom(target).Length).IsLessThan(1e-9);
            await Assert.That(after.Controls[partner].OffsetFrom(start.Controls[partner]).Length).IsLessThan(1e-9);
            await Assert.That(edits[0].Details.Length).IsEqualTo(1);
            await Assert.That(edits[1].Details.Length).IsEqualTo(1);
            await Assert.That(edits[1].Details[0].Index).IsEqualTo(partner);
            // The surface response is (2/3, 1/6). Its held neighbour sees (1/2, 1).
            await Assert.That(edits[0].Details[0].Offset.Z).IsEqualTo(12 * z / 7).Within(1e-9);
            await Assert.That(edits[1].Details[0].Offset.Z).IsEqualTo(-6 * z / 7).Within(1e-9);
        }
        await Assert.That(original[0].Details.IsDefault).IsTrue();
        await Assert.That(original[1].Details.IsDefault).IsTrue();
    }

    [Test]
    public async Task Should_recover_a_birth_level_displacement_and_keep_the_visible_fine_net_stationary()
    {
        var root = Sheet();
        FormCageLevel[] net = [default, default];
        var start = Replay(root, net);
        var corner = root.Faces[0].A;
        var partner = start.Faces[0][1];
        var birth = Birth(root, start);
        var target = start.Controls[corner].Along(new(0, 0, 1), 3);
        var held = start.Controls[partner];
        await Assert.That(root.TryFitRefinedPoints(net, birth, [new(corner, target)], 0, false, out var fit, [partner])).IsTrue();
        var edited = Replay(root, fit.ToArray());
        await Assert.That(edited.Controls[corner].OffsetFrom(target).Length).IsLessThan(1e-10);
        await Assert.That(edited.Controls[partner].OffsetFrom(held).Length).IsLessThan(1e-10);
        // The corner carries three quarters. The boundary station receives half.
        await Assert.That(fit[0].Details[0].Offset.Z).IsEqualTo(4d).Within(1e-12);
        await Assert.That(fit[1].Details[0].Offset.Z).IsEqualTo(-2d).Within(1e-12);

        var lifted = target.Along(new(0, 0, 1), 1);
        await Assert.That(root.TryFitRefinedPoints(fit.AsSpan(), birth, [new(partner, held), new(corner, lifted)], 0,
            false, out var again, [partner])).IsTrue();
        await Assert.That(again[0].Details.Length).IsEqualTo(1);
        await Assert.That(again[1].Details.Length).IsEqualTo(1);
        var final = Replay(root, again.ToArray());
        await Assert.That(final.Controls[partner].OffsetFrom(held).Length).IsLessThan(1e-10);
        await Assert.That(final.Controls[corner].OffsetFrom(lifted).Length).IsLessThan(1e-10);
    }

    [Test]
    public async Task Should_preserve_the_prior_detail_and_reject_missing_or_frozen_columns_atomically()
    {
        var root = Sheet();
        FormCageLevel[] chart = [default, new([new(24, new(0, 0, .25))])];
        var net = Replay(root, chart);
        var birth = Birth(root, net);
        var target = new FormControlMove(24, net.Controls[24].Along(new(0, 0, 1), 2));
        await Assert.That(root.TryFitRefinedPoints(chart, birth, [target], 0, false, out var changed)).IsTrue();
        await Assert.That(changed[1].Details.Single().Offset.Z).IsEqualTo(2.25);
        await Assert.That(chart[1].Details[0].Offset.Z).IsEqualTo(.25);
        await Assert.That(root.TryFitRefinedPoints(chart, birth, [target], 0, false, out _, [24])).IsFalse();
        await Assert.That(root.TryFitRefinedPoints(chart, birth, [target, target], 0, false, out _)).IsFalse();
        await Assert.That(root.TryFitRefinedPoints(chart, birth, [target], 0, false, out _, [25])).IsFalse();
        await Assert.That(root.TryFitRefinedPoints(chart, birth, [target], 0, false, out _, [-1])).IsFalse();
        await Assert.That(root.TryFitRefinedPoints(chart, birth, [new(24, new(0, 0, 100_001))], 0, false,
            out var refused)).IsFalse();
        await Assert.That(refused.IsEmpty).IsTrue();
        birth[24] = 0;
        await Assert.That(root.TryFitRefinedPoints(chart, birth, [target], 0, false, out _)).IsFalse();
        birth[24] = -1;
        await Assert.That(root.TryFitRefinedPoints(chart, birth, [target], 0, false, out _)).IsFalse();
        await Assert.That(() => root.TryFitRefinedPoints(chart, birth, [target], 0, true, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static FormControlCage3d Sheet() =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(10, 10, 1), (2, 2, 1)), out var cage)
            ? cage : throw new InvalidOperationException("Missing four-quad seed.");

    private static int[] Birth(FormControlCage3d cage, CatmullClarkRefinement mesh) =>
        Enumerable.Range(0, mesh.Controls.Length).Select(i => i < cage.Controls.Length ? 0 : 1).ToArray();

    private static CatmullClarkRefinement Replay(FormControlCage3d cage, FormCageLevel[] net) =>
        cage.TryReplayLevels(1, net, out var state) ? state : throw new InvalidOperationException("Invalid authored level.");

    private static Point3d[] Limits(CatmullClarkRefinement mesh) =>
        CatmullClarkSubdivision3d.TryEvaluateLimitVertices(mesh.Controls.AsSpan(), mesh.Faces.AsSpan(), out var points,
            mesh.Creases.AsSpan(), mesh.CornerSharpness.AsSpan()) ? points : throw new InvalidOperationException("No limits.");
}
