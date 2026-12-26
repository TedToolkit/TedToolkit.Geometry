// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts cad-geom/src/symmetry.rs::tests::a_circular_axis_turns_and_projects
// and feature-forms/src/symmetry.rs::tests for saved records and authored targets.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularSymmetryParityTests
{
    private static readonly Vector3d Up = new(0, 0, 1);

    [Test]
    public async Task Should_turn_the_picked_corner_project_the_center_and_average_multiple_authored_targets()
    {
        var cage = Panel();
        var turn = Derive(cage);
        await Assert.That(turn.GetOrbit(8).SequenceEqual([8, 6, 0, 2])).IsTrue();
        await Assert.That(turn.GetOrbit(4).SequenceEqual([4])).IsTrue();
        await Assert.That(turn.TryExpandFaceSelection([3, 1, 3], out var repeated)).IsTrue();
        await Assert.That(repeated.SequenceEqual([0, 1, 2, 3])).IsTrue();

        var single = Constrain(turn, [new(8, new(21, 25, 23))]);
        await CheckCorners(single, 21, 25, 23);
        var both = Constrain(turn, [new(8, new(30, 30, 20)), new(6, new(-40, 40, 20))]);
        await CheckCorners(both, 35, 35, 20);
        var axis = Constrain(turn, [new(4, new(3, -4, 30))]).Single();
        await Assert.That(axis).IsEqualTo(new FormControlMove(4, new(0, 0, 30)));
        await Assert.That(cage.Controls[8]).IsEqualTo(new Point3d(20, 20, 20));

        static async Task CheckCorners(FormControlMove[] moves, double x, double y, double z)
        {
            await Assert.That(moves.Select(move => move.Index).SequenceEqual([0, 2, 6, 8])).IsTrue();
            await Near(moves[0].Position, new(-x, -y, z));
            await Near(moves[1].Position, new(y, -x, z));
            await Near(moves[2].Position, new(-y, x, z));
            await Near(moves[3].Position, new(x, y, z));
        }
    }

    [Test]
    public async Task Should_keep_the_authored_partner_ids_and_the_native_mean_order_after_reloading()
    {
        var panel = Panel();
        var original = Derive(panel);
        var stored = original.Partners.ToArray();
        await Assert.That(FormCircularSymmetry3d.TryCreate(panel, original.Point, original.Direction,
            original.Sectors, stored, out var restored)).IsTrue();
        Array.Fill(stored, 4);
        var symmetry = restored ?? throw new InvalidOperationException("Missing saved symmetry.");
        await Assert.That(symmetry.Partners.SequenceEqual(original.Partners)).IsTrue();
        await Assert.That(symmetry.GetOrbit(6).SequenceEqual([6, 0, 2, 8])).IsTrue();

        // The highest picked index, 8, leads the orbit. Its Z, then 6's and
        // then 0's sum to zero. Adding 0 and 8 first would retain the small Z.
        FormControlMove[] targets = [new(6, new(0, 0, 1e-13)), new(0, new(0, 0, -10_000)), new(8, new(0, 0, 10_000))];
        var moves = Constrain(symmetry, targets);
        await Assert.That(moves.Length).IsEqualTo(4);
        await Assert.That(moves.All(move => move.Position == default)).IsTrue();
        await Assert.That(moves.SequenceEqual(Constrain(symmetry, targets.Reverse().ToArray()))).IsTrue();

        var authored = Constrain(symmetry, [new(8, new(11, 13, 17)), new(8, new(31, 32, 29))]);
        var controls = panel.Controls.ToArray();
        foreach (var move in authored)
            controls[move.Index] = move.Position;
        var edited = Derive(new(controls, panel.Faces));
        await Assert.That(edited.Partners.SequenceEqual(symmetry.Partners)).IsTrue();
        await Near(controls[8], new(31, 32, 29));
        await Near(controls[6], new(-32, 31, 29));
    }

    [Test]
    public async Task Should_use_the_axis_point_nearest_the_origin_and_honor_the_authored_sense()
    {
        var panel = Panel(x: 5);
        await Assert.That(FormCircularSymmetry3d.TryDerive(panel, new(5, 0, 7), new(0, 0, -2), 4, out var binding)).IsTrue();
        var turn = binding ?? throw new InvalidOperationException("Missing clockwise symmetry.");
        await Assert.That(turn.Point).IsEqualTo(new Point3d(5, 0, 0));
        await Assert.That(turn.Direction).IsEqualTo(new Vector3d(0, 0, -1));
        await Assert.That(turn.GetOrbit(8).SequenceEqual([8, 2, 0, 6])).IsTrue();
        var copies = Constrain(turn, [new(5, new(6, 0, 1)), new(4, new(8, 4, -2))]);
        await Assert.That(copies.Select(move => move.Index).SequenceEqual([1, 3, 4, 5, 7])).IsTrue();
        await Near(copies[0].Position, new(5, -1, 1));
        await Near(copies[1].Position, new(4, 0, 1));
        await Near(copies[2].Position, new(5, 0, -2));
        await Near(copies[3].Position, new(6, 0, 1));
        await Near(copies[4].Position, new(5, 1, 1));
    }

    [Test]
    public async Task Should_follow_eight_sectors_of_the_tube_and_reject_a_premature_return()
    {
        await Assert.That(FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Tube, new(new(40, 40, 30), (2, 2, 1), 20, 12),
            out var tube)).IsTrue();
        var source = tube ?? throw new InvalidOperationException("Missing tube.");
        var turn = Derive(source, 8);
        await Assert.That(turn.GetOrbit(0).SequenceEqual(Enumerable.Range(0, 8))).IsTrue();
        await Assert.That(turn.TryExpandFaceSelection([0], out var outer)).IsTrue();
        await Assert.That(outer.SequenceEqual(Enumerable.Range(0, 8).Select(i => i * 2))).IsTrue();
        await Assert.That(Constrain(turn, [new(0, new(21, 0, -15))]).Length).IsEqualTo(8);
        await Assert.That(FormCircularSymmetry3d.TryCreate(source, default, Up, 16, turn.Partners, out _)).IsFalse();
        await Assert.That(FormCircularSymmetry3d.TryDerive(source, default, Up, 3, out _)).IsFalse();
        var points = source.Controls.ToArray();
        points[0] = new(29, 3, -13);
        await Assert.That(FormCircularSymmetry3d.TryDerive(new(points, source.Faces), default, Up, 8, out _)).IsFalse();
    }

    [Test]
    public async Task Should_keep_a_half_turn_only_when_the_saved_indices_agree_with_the_positions_and_the_cycles()
    {
        var panel = Panel();
        var half = Derive(panel, 2);
        var saved = half.Partners.ToArray();
        foreach (var (by, fits) in new[] { (1.5e-6, true), (2.5e-6, false) })
        {
            var points = panel.Controls.ToArray();
            points[0] = points[0] with { Z = 20 + by };
            var raised = new FormControlCage3d(points, panel.Faces);
            await Assert.That(FormCircularSymmetry3d.TryCreate(raised, default, Up, 2, saved, out _)).IsEqualTo(fits);
            await Assert.That(FormCircularSymmetry3d.TryDerive(raised, default, Up, 2, out var again)).IsEqualTo(fits);
            if (again is not null)
                await Assert.That(again.Partners.SequenceEqual(saved)).IsTrue();
        }

        var identity = Enumerable.Range(0, saved.Length).ToArray();
        await Assert.That(FormCircularSymmetry3d.TryCreate(panel, default, Up, 2, identity, out _)).IsFalse();
        var invalid = panel.Faces.ToArray();
        invalid[3] = new(4, 7, 8, 5);
        await Assert.That(FormCircularSymmetry3d.TryCreate(new(panel.Controls, invalid), default, Up, 2, saved, out _)).IsFalse();
        var repeated = new FormControlCage3d(panel.Controls, [.. invalid, invalid[0]]);
        await Assert.That(FormCircularSymmetry3d.TryDerive(repeated, default, Up, 2, out _)).IsFalse();

        // Rotation about the center fixes the square face as a region, not its individual corners.
        var quad = new FormControlCage3d([new(1, 1, 0), new(-1, 1, 0), new(-1, -1, 0), new(1, -1, 0)],
            [new(2, 3, 0, 1)]);
        var quarter = Derive(quad);
        await Assert.That(quarter.TryExpandFaceSelection([0], out var fixedFace)).IsTrue();
        await Assert.That(fixedFace.SequenceEqual([0])).IsTrue();
    }

    [Test]
    public async Task Should_refuse_invalid_axes_short_orbits_and_unknown_edit_ids_atomically()
    {
        var cage = Panel();
        var map = Derive(cage);
        foreach (var count in new[] { -1, 0, 1, 65 })
            await Assert.That(FormCircularSymmetry3d.TryDerive(cage, default, Up, count, out _)).IsFalse();
        foreach (var axis in new[] { default(Vector3d), new(0, 0, 1e-9), new(double.NaN, 1, 0), new(double.MaxValue, 0, 0) })
            await Assert.That(FormCircularSymmetry3d.TryDerive(cage, default, axis, 4, out _)).IsFalse();
        await Assert.That(FormCircularSymmetry3d.TryDerive(cage, new(double.NaN, 0, 1), Up, 4, out _)).IsFalse();
        await Assert.That(FormCircularSymmetry3d.TryCreate(cage, default, Up, 4, map.Partners[..8], out _)).IsFalse();
        foreach (var (from, to) in new[] { (8, -1), (8, 9), (6, 8), (8, 4) })
        {
            var bad = map.Partners.ToArray();
            bad[from] = to;
            await Assert.That(FormCircularSymmetry3d.TryCreate(cage, default, Up, 4, bad, out _)).IsFalse();
        }
        await Assert.That(map.TryExpandFaceSelection([0, 4], out var missing)).IsFalse();
        await Assert.That(missing.Length).IsEqualTo(0);
        await Assert.That(() => map.GetOrbit(-1)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(map.TryConstrain([new(4, default), new(9, default)], out var unknown)).IsFalse();
        await Assert.That(unknown.Length).IsEqualTo(0);
        await Assert.That(map.TryConstrain([new(4, new(0, 0, double.NaN))], out var invalid)).IsFalse();
        await Assert.That(invalid.Length).IsEqualTo(0);
        await Assert.That(Constrain(map, []).Length).IsEqualTo(0);
    }

    private static FormControlCage3d Panel(double x = 0)
    {
        var points = new Point3d[9];
        for (var i = 0; i < points.Length; i++)
            points[i] = new(x + (i % 3 - 1) * 20, (i / 3 - 1) * 20, 20);
        return new(points, [new(0, 1, 4, 3), new(1, 2, 5, 4), new(3, 4, 7, 6), new(4, 5, 8, 7)]);
    }

    private static FormCircularSymmetry3d Derive(FormControlCage3d cage, int sectors = 4)
    {
        if (!FormCircularSymmetry3d.TryDerive(cage, default, Up, sectors, out var turn))
            throw new InvalidOperationException("Missing rotational correspondence.");
        return turn;
    }

    private static FormControlMove[] Constrain(FormCircularSymmetry3d turn, FormControlMove[] targets)
    {
        if (!turn.TryConstrain(targets, out var moves))
            throw new InvalidOperationException("A valid edit was refused.");
        return moves;
    }

    private static async Task Near(Point3d actual, Point3d expected) =>
        await Assert.That(actual.OffsetFrom(expected).Length).IsLessThan(1e-12);
}
