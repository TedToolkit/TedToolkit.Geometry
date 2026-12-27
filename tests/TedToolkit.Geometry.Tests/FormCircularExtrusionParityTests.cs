// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::circular_symmetry_drives_creases_extrusion_and_refinement_around_the_axis
// and feature-forms/src/hierarchy/extrusion/mirror.rs::offsets.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularExtrusionParityTests
{
    [Test]
    public async Task Should_extrude_the_creased_tube_and_refine_the_next_four_logical_slots()
    {
        var tube = Tube();
        var turn = Bind(tube);
        if (!turn.TryExpandCreaseSelection(tube, [new(0, 8)], [], 2, out var edges, out _))
            throw new InvalidOperationException("Missing circular creases.");
        var creases = edges.Select(e => new SubdivisionCrease(e, 2)).ToArray();
        await Assert.That(creases.Length).IsEqualTo(4);

        // Slot zero is the first exterior wall with X > 13 and Y >= 0.
        if (!turn.TryExtrudeFaces(tube, [0], new(3, 0, 0), out var edit, creases))
            throw new InvalidOperationException("The outer wall did not lift.");
        var step = edit.Extrusion;
        var moved = step.Cage;
        await Assert.That(edit.Faces.SequenceEqual([0, 4, 8, 12])).IsTrue();
        await Assert.That(moved.Controls.Length).IsEqualTo(tube.Controls.Length + 16);
        await Assert.That(moved.Faces.Length).IsEqualTo(tube.Faces.Length + 16);
        await Assert.That(step.Walls.Length).IsEqualTo(16);
        await Assert.That(step.Walls[0].Face).IsEqualTo(48);
        await Assert.That(edit.History.Creases.Length).IsEqualTo(8);
        Vector3d[] radial = [new(3, 0, 0), new(0, 3, 0), new(-3, 0, 0), new(0, -3, 0)];
        for (var i = 0; i < 4; i++)
        {
            var a = 2 * i;
            var cap = step.CapControls[a];
            var delta = moved.Controls[cap].OffsetFrom(tube.Controls[a]);
            await Assert.That(delta.Subtract(radial[i]).Length).IsLessThan(1e-12);
            await Assert.That(moved.Controls[a]).IsEqualTo(tube.Controls[a]);
            await Assert.That(moved.Faces[4 * i].A).IsEqualTo(cap);
            await Assert.That(edit.Symmetry.Partners[cap]).IsEqualTo(step.CapControls[(a + 2) % 8]);
            await Assert.That(edit.History.Creases.Contains(new(new(a, a + 8), 2))).IsTrue();
            await Assert.That(edit.History.Creases.Contains(new(new(cap, step.CapControls[a + 8]), 2))).IsTrue();
        }

        // Top annulus with Y > 1, |X| < 15 and Z > 1. Cap and wall IDs are
        // available for a later hierarchy operation through the rebound map.
        if (!moved.TryRefineCircularFaces(edit.History, edit.Symmetry, [34], 2, 1, out var split))
            throw new InvalidOperationException("The rebound cage lost its refinement correspondence.");
        await Assert.That(split.History.Splits.Select(s => s.Face).SequenceEqual([34, 38, 42, 46])).IsTrue();
        await Assert.That(split.Layout.Charts.Count(chart => !chart.Boundary.IsDefaultOrEmpty))
            .IsEqualTo(edit.Layout.Charts.Length + 4);
        await Assert.That(split.Layout.Evaluator.Creases.Length).IsEqualTo(16);
        await Assert.That(split.Layout.Evaluator.Creases.All(c => c.Sharpness == 1)).IsTrue();
        await Assert.That(split.Symmetry.Partners.Length).IsEqualTo(split.Layout.Evaluator.Controls.Length);
    }

    [Test]
    public async Task Should_use_the_first_pick_for_the_orbit_and_copy_the_corner_sharpness_to_the_caps()
    {
        var tube = Tube();
        var turn = Bind(tube);
        var corners = new double[tube.Controls.Length];
        foreach (var id in turn.GetOrbit(0))
            corners[id] = 2.5;
        if (!turn.TryExtrudeFaces(tube, [4, 0], new(3, 0, 1), out var edit, cornerSharpness: corners))
            throw new InvalidOperationException("Missing copies.");
        var step = edit.Extrusion;
        var east = step.Cage.Controls[step.CapControls[0]].OffsetFrom(tube.Controls[0]);
        var north = step.Cage.Controls[step.CapControls[2]].OffsetFrom(tube.Controls[2]);
        await Assert.That(north.Subtract(new(3, 0, 1)).Length).IsLessThan(1e-12);
        await Assert.That(east.Subtract(new(0, -3, 1)).Length).IsLessThan(1e-12);
        await Assert.That(edit.History.CornerSharpness.Count(c => c == 2.5)).IsEqualTo(8);
        await Assert.That(edit.History.CornerSharpness[step.CapControls[0]]).IsEqualTo(2.5);
        await Assert.That(edit.History.CornerSharpness[0]).IsEqualTo(2.5);
    }

    [Test]
    public async Task Should_keep_a_joined_region_on_the_axis_and_move_the_shared_station_in_place()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (2, 2, 1)), out var panel))
            throw new InvalidOperationException("Expected a square patch.");
        var turn = Bind(panel);
        if (!turn.TryExtrudeFaces(panel, [0], new(3, -1, 2), out var edit) ||
            !panel.TryExtrudeFaces([0, 1, 2, 3], new(0, 0, 2), out var axial))
            throw new InvalidOperationException("No axial displacement.");
        var step = edit.Extrusion;
        var centre = panel.Faces[0].C;
        await Assert.That(step.CapControls[centre]).IsEqualTo(centre);
        await Assert.That(step.Walls.Length).IsEqualTo(8);
        await Assert.That(step.Cage.Controls.Length).IsEqualTo(17);
        await Assert.That(step.Cage.Controls.SequenceEqual(axial.Cage.Controls)).IsTrue();
        await Assert.That(step.Cage.Faces.SequenceEqual(axial.Cage.Faces)).IsTrue();
        await Assert.That(turn.TryExtrudeFaces(panel, [0], new(3, 0, 0), out var flat)).IsFalse();
        await Assert.That(flat).IsNull();
        await Assert.That(turn.TryExtrudeFaces(panel, [1], new(3, 0, 1e-10), out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_an_invalid_or_unrebindable_edit_without_releasing_a_partial_cage()
    {
        var tube = Tube();
        var turn = Bind(tube);
        var original = tube.Controls.ToArray();
        var partners = turn.Partners.ToArray();
        Vector3d delta = new(3, 0, 0);
        await Assert.That(turn.TryExtrudeFaces(tube, [], delta, out _)).IsFalse();
        await Assert.That(turn.TryExtrudeFaces(tube, [0, 0], delta, out _)).IsFalse();
        await Assert.That(turn.TryExtrudeFaces(tube, [-1], delta, out _)).IsFalse();
        await Assert.That(turn.TryExtrudeFaces(tube, [tube.Faces.Length], delta, out _)).IsFalse();
        await Assert.That(turn.TryExtrudeFaces(tube, Enumerable.Range(0, tube.Faces.Length).ToArray(), delta,
            out var closed)).IsFalse();
        await Assert.That(closed).IsNull();
        await Assert.That(turn.TryExtrudeFaces(tube, [0], default, out _)).IsFalse();
        await Assert.That(turn.TryExtrudeFaces(tube, [0], new(double.NaN, 0, 0), out _)).IsFalse();
        await Assert.That(turn.TryExtrudeFaces(tube, [0], new(1e6, 0, 0), out _)).IsFalse();
        await Assert.That(turn.TryExtrudeFaces(tube, [0], delta, out _, [new(new(0, 8), 2)])).IsFalse();
        // Moving each outside corner onto the inner wall makes partner lookup ambiguous.
        await Assert.That(turn.TryExtrudeFaces(tube, [0], new(-8, 0, 0), out var collapsed)).IsFalse();
        await Assert.That(collapsed).IsNull();
        await Assert.That(() => turn.TryExtrudeFaces(tube, [0], delta, out _,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
        await Assert.That(turn.Partners.SequenceEqual(partners)).IsTrue();
        await Assert.That(tube.Controls.SequenceEqual(original)).IsTrue();
    }

    private static FormControlCage3d Tube() =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Tube, new(new(40, 40, 30), (2, 2, 1), 20, 12), out var tube)
            ? tube : throw new InvalidOperationException("No tube.");

    private static FormCircularSymmetry3d Bind(FormControlCage3d cage) =>
        FormCircularSymmetry3d.TryDerive(cage, default, new(0, 0, 1), 4, out var turn)
            ? turn : throw new InvalidOperationException("No quarter-turn symmetry.");
}
