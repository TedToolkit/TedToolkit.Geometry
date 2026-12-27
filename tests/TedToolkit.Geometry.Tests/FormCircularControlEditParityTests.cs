// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::make_circular_repeats_a_pulled_sector_and_turned_copies_follow_edits_scale_undo_and_reopen
// through the saved geometric correspondence, using placement.rs::{try_rigid,apply_affine}.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularControlEditParityTests
{
    [Test]
    public async Task Should_turn_a_single_authored_edit_and_fit_every_station_of_its_limit_orbit()
    {
        var (tube, turn, kept) = Tube();
        var origin = tube.Controls[kept];
        var target = new Point3d(origin.X + 2, origin.Y + 1, origin.Z - 3);
        var baseEdit = Apply(turn, tube, [new(kept, target)], null);
        await Assert.That(baseEdit.WholeForm).IsFalse();
        var ring = turn.GetOrbit(kept);
        await Assert.That(ring.Length).IsEqualTo(8);
        for (var i = 0; i < ring.Length; i++)
            await Near(baseEdit.Cage.Controls[ring[i]], Turn(target, i));
        await Assert.That(tube.Controls[kept]).IsEqualTo(origin);

        var before = Stations(baseEdit.Cage);
        var lifted = before[kept] with { Z = before[kept].Z + 1.5 };
        var edited = Apply(baseEdit.Symmetry, baseEdit.Cage, [new(kept, lifted)], 1);
        await Assert.That(edited.WholeForm).IsFalse();
        var after = Stations(edited.Cage);
        for (var step = 0; step < ring.Length; step++)
            await Near(after[ring[step]], Turn(lifted, step));
        await Near(after[ring[4]], new(-lifted.X, -lifted.Y, lifted.Z));
        await Assert.That(turn.Partners.SequenceEqual(edited.Symmetry.Partners)).IsTrue();
        await Assert.That(Math.Abs(edited.Cage.Controls[kept].Z - lifted.Z)).IsGreaterThan(1e-4);
        var others = Enumerable.Range(0, tube.Controls.Length).Except(ring).ToArray();
        foreach (var id in others)
            await Assert.That(edited.Cage.Controls[id]).IsEqualTo(baseEdit.Cage.Controls[id]);

        // A stretch across X could be averaged into a valid ring by a
        // sector-local edit. The whole-net affine branch must reject it.
        var scaled = Apply(edited.Symmetry, edited.Cage, All(edited.Cage.Controls.ToArray(), p =>
            new(1.5 * p.X, 1.5 * p.Y, 1.5 * p.Z)), null);
        await Assert.That(scaled.WholeForm).IsTrue();
        await Near(scaled.Symmetry.Point, default);
        await Assert.That(scaled.Symmetry.Direction.Subtract(turn.Direction).Length).IsLessThan(1e-10);
        await Assert.That(scaled.Symmetry.Partners.SequenceEqual(turn.Partners)).IsTrue();
        for (var i = 0; i < tube.Controls.Length; i++)
        {
            var p = edited.Cage.Controls[i];
            await Near(scaled.Placement.ToWorld(scaled.Cage.Controls[i]), new(1.5 * p.X, 1.5 * p.Y, 1.5 * p.Z));
        }
        var snapshot = scaled.Cage.Controls.ToArray();
        var stretch = All(snapshot, p => scaled.Placement.ToWorld(p) with { X = 2 * scaled.Placement.ToWorld(p).X });
        await Assert.That(scaled.Symmetry.TryFitControlEdits(scaled.Cage, stretch, null, out var refused,
            scaled.Placement)).IsFalse();
        await Assert.That(refused).IsNull();
        await Assert.That(scaled.Cage.Controls.SequenceEqual(snapshot)).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_a_rigid_placement_from_the_linear_remainder_and_move_a_frozen_ring_with_the_whole()
    {
        var (tube, turn, kept) = Tube();
        var orbit = turn.GetOrbit(kept);
        var tilted = Frame3d.Identity.Rotate(new(1, 0, 0), Math.PI / 2).Translate(new(3, 5, 7));
        var placed = All(tube.Controls.ToArray(), p => tilted.ToWorld(p)).Reverse().ToArray();
        if (!turn.TryFitControlEdits(tube, placed, null, out var rigid, frozen: orbit))
            throw new InvalidOperationException("Expected a whole rigid placement.");
        await Assert.That(rigid.WholeForm).IsTrue();
        await Assert.That(ReferenceEquals(tube, rigid.Cage)).IsTrue();
        await Assert.That(ReferenceEquals(turn, rigid.Symmetry)).IsTrue();
        foreach (var (id, expected) in placed)
            await Near(rigid.Placement.ToWorld(rigid.Cage.Controls[id]), expected);
        var slide = All(Stations(rigid.Cage), p => rigid.Placement.ToWorld(new Point3d(p.X, p.Y, 2 * p.Z)));
        if (!rigid.Symmetry.TryFitControlEdits(rigid.Cage, slide, 1, out var longer, rigid.Placement, orbit))
            throw new InvalidOperationException("Expected an axial stretch in the placed frame.");
        await Assert.That(longer.WholeForm).IsTrue();
        var limits = Stations(longer.Cage);
        foreach (var (id, expected) in slide)
            await Near(longer.Placement.ToWorld(limits[id]), expected);

        var held = rigid.Placement.ToWorld(tube.Controls[kept]);
        var request = held with { Z = held.Z + 2 };
        await Assert.That(turn.TryFitControlEdits(tube, [new(kept, request)], null, out var refused, rigid.Placement,
            orbit)).IsFalse();
        await Assert.That(refused).IsNull();
        var local = Apply(turn, tube, [new(kept, request)], null, rigid.Placement);
        await Near(local.Placement.ToWorld(local.Cage.Controls[kept]), request);
        await Assert.That(local.WholeForm).IsFalse();
    }

    [Test]
    public async Task Should_recognise_a_whole_surface_translation_before_counting_its_289_authored_limit_points()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (16, 16, 1)), out var panel) ||
            !FormCircularSymmetry3d.TryDerive(panel, default, new(0, 0, 1), 4, out var turn))
            throw new InvalidOperationException("Missing guide grid.");
        var limits = Stations(panel);
        var drag = All(limits, p => new(p.X + 9, p.Y - 2, p.Z + 1));
        await Assert.That(drag.Length).IsEqualTo(289);
        var placed = Apply(turn, panel, drag, 1);
        await Assert.That(placed.WholeForm).IsTrue();
        await Near(placed.Placement.Origin, new(9, -2, 1));
        await Assert.That(placed.Cage.Controls.SequenceEqual(panel.Controls)).IsTrue();
        await Assert.That(turn.TryFitControlEdits(panel, drag.AsSpan(1), 1, out var tooMany)).IsFalse();
        await Assert.That(tooMany).IsNull();
    }

    [Test]
    public async Task Should_map_an_offset_axis_and_preserve_the_input_on_rejected_picks_and_displacements()
    {
        var (cage, _, kept) = Tube();
        var controls = cage.Controls.ToArray();
        var shifted = new FormControlCage3d(controls.Select(p => new Point3d(p.X + 7, p.Y - 3, p.Z)).ToArray(), cage.Faces);
        if (!FormCircularSymmetry3d.TryDerive(shifted, new(7, -3, 10), new(0, 0, 1), 8, out var turn))
            throw new InvalidOperationException("Missing saved offset axis.");
        var requests = All(shifted.Controls.ToArray(), p => new(p.X * 2, p.Y * 2, p.Z * .75));
        var scaled = Apply(turn, shifted, requests, null);
        await Near(scaled.Symmetry.Point, new(14, -6, 0));
        await Assert.That(scaled.Symmetry.Partners.SequenceEqual(turn.Partners)).IsTrue();
        var orbit = turn.GetOrbit(kept);
        var target = new FormControlMove(kept, new(27, 0, 1));
        await Assert.That(turn.TryFitControlEdits(shifted, [target, target], 1, out _)).IsFalse();
        await Assert.That(turn.TryFitControlEdits(shifted, [target], 5, out _)).IsFalse();
        await Assert.That(turn.TryFitControlEdits(shifted, [target], null, out _, frozen: [kept])).IsFalse();
        await Assert.That(turn.TryFitControlEdits(shifted, [target], null, out _, frozen: orbit)).IsFalse();
        await Assert.That(turn.TryFitControlEdits(shifted, [new(-1, default)], null, out _)).IsFalse();
        await Assert.That(turn.TryFitControlEdits(shifted, [new(kept, new(double.NaN, 0, 0))], null, out _)).IsFalse();
        await Assert.That(turn.TryFitControlEdits(shifted, All(shifted.Controls.ToArray(), p => p with { Z = p.Z + 100_001 }),
            null, out var far)).IsFalse();
        await Assert.That(far).IsNull();
        await Assert.That(turn.TryFitControlEdits(cage, [target], null, out _)).IsFalse();
        await Assert.That(shifted.Controls[kept].X).IsEqualTo(27d).Within(1e-9);
    }

    private static (FormControlCage3d Tube, FormCircularSymmetry3d Turn, int Kept) Tube()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Tube,
            new(new(40, 40, 30), (2, 2, 1), 20, 12), out var tube))
            throw new InvalidOperationException("Missing tube.");
        var points = tube.Controls.ToArray();
        var kept = Array.FindIndex(points, p => p.X > 15 && Math.Abs(p.Y) < 1e-9);
        var count = 0;
        for (var id = 0; id < points.Length; id++)
            if (Math.Abs(points[id].X) < 1e-9 && points[id].Y > 0)
            {
                var point = points[id];
                points[id] = new(point.X + 3, point.Y + 7, point.Z + 2);
                count++;
            }
        var pulled = new FormControlCage3d(points, tube.Faces);
        if (count != 6 || FormCircularSymmetry3d.Project(pulled, default, new(0, 0, 1), 8, out var projection,
            out _, kept, .001) != FormCircularProjectionStatus.Success || projection is null)
            throw new InvalidOperationException("Missing kept sector.");
        return (projection.Cage, projection.Symmetry, kept);
    }

    private static FormControlMove[] All(Point3d[] points, Func<Point3d, Point3d> map) =>
        points.Select((point, id) => new FormControlMove(id, map(point))).ToArray();

    private static FormCircularControlEdit Apply(FormCircularSymmetry3d turn, FormControlCage3d cage,
        FormControlMove[] targets, int? levels, Frame3d frame = default) =>
        turn.TryFitControlEdits(cage, targets, levels, out var edit, frame)
            ? edit : throw new InvalidOperationException("No constrained edit.");

    private static Point3d Turn(Point3d p, int steps)
    {
        var (sin, cos) = Math.SinCos(Math.PI * steps / 4);
        return new(p.X * cos - p.Y * sin, p.Y * cos + p.X * sin, p.Z);
    }

    private static Point3d[] Stations(FormControlCage3d cage)
    {
        if (!CatmullClarkSubdivision3d.TryRefine(cage, out var net) ||
            !CatmullClarkSubdivision3d.TryEvaluateLimitVertices(net.Controls.AsSpan(), net.Faces.AsSpan(), out var points))
            throw new InvalidOperationException("Missing limit stations.");
        return points[..cage.Controls.Length];
    }

    private static async Task Near(Point3d point, Point3d expected) =>
        await Assert.That(point.OffsetFrom(expected).Length).IsLessThan(1e-8);
}
