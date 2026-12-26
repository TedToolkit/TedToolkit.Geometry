// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype/pull.rs orbit selection, reach,
// frozen partners and held points with a four-sector control cage.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularPullParityTests
{
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    public async Task Should_use_the_nearest_selected_foot_once_and_rotate_it_instead_of_averaging_landings()
    {
        var (cage, turn) = Panel();
        var box = Wall();
        // The box spans X=14..16. Picking only -X must not admit the
        // unpicked +X leader even though that control is nearer.
        await Assert.That(FormTargetPull.TryPlanCircularControls(box, cage, turn,
            new(Selection: [3]), out var far)).IsTrue();
        await Assert.That(far.Leaders.Single()).IsEqualTo(3);
        await Near(far.Targets.Single(move => move.Index == 3).Position, new(14, 0, 20));

        await Assert.That(FormTargetPull.TryPlanCircularControls(box, cage, turn,
            new(Selection: [3, 7, 5, 1, 4]), out var plan)).IsTrue();
        await Assert.That(plan.Leaders.Single()).IsEqualTo(5);
        await Assert.That(plan.Targets.Select(move => move.Index).SequenceEqual([1, 3, 5, 7])).IsTrue();
        await Near(plan.Targets[0].Position, new(0, -16, 20));
        await Near(plan.Targets[1].Position, new(-16, 0, 20));
        await Near(plan.Targets[2].Position, new(16, 0, 20));
        await Near(plan.Targets[3].Position, new(0, 16, 20));
        await Assert.That(plan.Skipped.Single()).IsEqualTo(new FormCircularPullRejection(4, FormCircularPullSkip.HeldOnAxis));
        await Assert.That(cage.Controls[5]).IsEqualTo(new Point3d(20, 0, 20));
    }

    [Test]
    public async Task Should_break_equal_ray_distances_by_pick_order_and_choose_in_control_order_by_default()
    {
        var (cage, turn) = Panel();
        var sheet = Sheet();
        await Assert.That(FormTargetPull.TryPlanCircularControls(sheet, cage, turn,
            new(Selection: [8, 6, 0, 2, 7, 5], Direction: Up), out var picked)).IsTrue();
        await Assert.That(picked.Leaders.SequenceEqual([8, 7])).IsTrue();
        await Assert.That(picked.Targets.Length).IsEqualTo(8);
        await Assert.That(picked.Skipped.IsEmpty).IsTrue();

        await Assert.That(FormTargetPull.TryPlanCircularControls(sheet, cage, turn,
            new(AlongNormals: true), out var all)).IsTrue();
        await Assert.That(all.Leaders.SequenceEqual([0, 1, 4])).IsTrue();
        await Assert.That(all.Targets.Length).IsEqualTo(9);
        await Assert.That(all.Targets.All(move => Math.Abs(move.Position.Z) < 1e-8)).IsTrue();
    }

    [Test]
    public async Task Should_count_a_missed_ray_as_infinite_and_report_its_failure_only_if_the_entire_orbit_misses()
    {
        var (cage, turn) = Panel();
        var box = Wall();
        Vector3d right = new(1, 0, 0);
        // At Y=20 control 7 misses both ways. The +X ray of control 3
        // nevertheless meets the box. The fixed centre only moves off axis.
        await Assert.That(FormTargetPull.TryPlanCircularControls(box, cage, turn,
            new(Selection: [7, 3, 4], Direction: right), out var hit)).IsTrue();
        await Assert.That(hit.Leaders.Single()).IsEqualTo(3);
        await Assert.That(hit.Skipped.Single().Reason).IsEqualTo(FormCircularPullSkip.HeldOnAxis);
        await Near(hit.Targets.Single(m => m.Index == 3).Position, new(14, 0, 20));

        await Assert.That(FormTargetPull.TryPlanCircularControls(box, cage, turn,
            new(Selection: [7, 1], Direction: right), out var miss)).IsFalse();
        await Assert.That(miss.Targets.IsEmpty).IsTrue();
        await Assert.That(miss.Skipped.Single()).IsEqualTo(new FormCircularPullRejection(7, FormCircularPullSkip.NoCrossing));
    }

    [Test]
    public async Task Should_test_reach_on_the_actual_walk_and_protect_the_other_copies_before_selecting_a_leader()
    {
        var (cage, turn) = Panel();
        var box = Wall();
        // The nearest meeting is four away, but a positive unit offset lands
        // three away. The final distance, not the meeting distance, limits it.
        await Assert.That(FormTargetPull.TryPlanCircularControls(box, cage, turn,
            new(1, [3, 5], MaxDistance: 3.01), out var ok)).IsTrue();
        await Near(ok.Targets.Single(m => m.Index == 5).Position, new(17, 0, 20));
        await Assert.That(FormTargetPull.TryPlanCircularControls(box, cage, turn,
            new(1, [3, 5], MaxDistance: 2.99, Direction: new(1, 0, 0)), out var shortWalk)).IsFalse();
        await Assert.That(shortWalk.Skipped.Single()).IsEqualTo(new FormCircularPullRejection(5, FormCircularPullSkip.OutOfReach));

        await Assert.That(FormTargetPull.TryPlanCircularControls(box, cage, turn,
            new(Selection: [4, 5, 7], Locked: [4], Frozen: [1]), out var pinned)).IsFalse();
        await Assert.That(pinned.Targets.IsEmpty).IsTrue();
        await Assert.That(pinned.Skipped.Select(s => s.Index).SequenceEqual([4, 5, 7])).IsTrue();
        await Assert.That(pinned.Skipped.Select(s => s.Reason).SequenceEqual(
            [FormCircularPullSkip.Locked, FormCircularPullSkip.Frozen, FormCircularPullSkip.Frozen])).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_blocked_faces_and_refuse_invalid_requests_before_publishing_positions()
    {
        var (cage, turn) = Panel();
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var (above, about) = Panel(5, 5, 4);
        await Assert.That(FormTargetPull.TryPlanCircularControls(box, above, about,
            new(Selection: [0], Faces: [new(0)], Direction: Up), out var hidden)).IsFalse();
        await Assert.That(hidden.Skipped.Single().Reason).IsEqualTo(FormCircularPullSkip.Occluded);

        await Assert.That(() => Attempt(new(Selection: []))).Throws<ArgumentException>();
        await Assert.That(() => Attempt(new(Selection: [8, 8]))).Throws<ArgumentException>();
        await Assert.That(() => Attempt(new(Frozen: [9]))).Throws<ArgumentException>();
        await Assert.That(() => Attempt(new(Direction: default(Vector3d)))).Throws<ArgumentException>();
        await Assert.That(() => Attempt(new(Direction: Up, AlongNormals: true))).Throws<ArgumentException>();
        await Assert.That(() => Attempt(new(MaxDistance: 0))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.TryPlanCircularControls(Sheet(), cage, turn, new(-1), out _))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => FormTargetPull.TryPlanCircularControls(box, cage, turn, new(), out _, new(true)))
            .Throws<OperationCanceledException>();

        bool Attempt(FormCircularPullOptions options) => FormTargetPull.TryPlanCircularControls(box, cage, turn, options, out _);
    }

    private static async Task Near(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-7);

    private static (FormControlCage3d Cage, FormCircularSymmetry3d Turn) Panel(double x = 0, double y = 0, double step = 20)
    {
        var points = new Point3d[9];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(x + (i % 3 - 1) * step, y + (i / 3 - 1) * step, 20);
        var cage = new FormControlCage3d(points, [new(0, 1, 4, 3), new(1, 2, 5, 4), new(3, 4, 7, 6), new(4, 5, 8, 7)]);
        if (!FormCircularSymmetry3d.TryDerive(cage, new(x, y, 0), Up, 4, out var turn))
            throw new InvalidOperationException("Missing four-sector symmetry.");
        return (cage, turn);
    }

    private static Brep Wall()
    {
        if (!Frame3d.TryCreate(new(14, -2, 0), new(1, 0, 0), new(0, 1, 0), out var frame))
            throw new InvalidOperationException("A rectangular target needs an orthonormal frame.");
        return BrepPrimitives.CreateBox(frame, 2, 4, 30);
    }

    private static Brep Sheet() => BrepPrimitives.CreateSurfaceSheet(new BSplineSurface(1, 1,
        [new(-30, -30, 0), new(-30, 30, 0), new(30, -30, 0), new(30, 30, 0)], [0, 0, 1, 1], [0, 0, 1, 1]));
}
