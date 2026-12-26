// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/forms_prototype.rs::tests::circular_symmetry_drives_creases_extrusion_and_refinement_around_the_axis.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularCreaseParityTests
{
    [Test]
    public async Task Should_turn_the_outer_wall_crease_into_four_distinct_edges_at_sharpness_two()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Tube,
                new(new(40, 40, 30), (2, 2, 1), 20, 12), out var tube))
            throw new InvalidOperationException("Missing tube.");

        var turn = Bind(tube);
        // The first outer vertical edge has X=20 and Y=0 at both ends.
        var before = turn.Partners.ToArray();
        await Assert.That(turn.TryExpandCreaseSelection(tube, [new(0, 8)], [], 2, out var edges, out var vertices)).IsTrue();
        CageEdge[] expected = [new(0, 8), new(2, 10), new(4, 12), new(6, 14)];
        await Assert.That(edges.SequenceEqual(expected)).IsTrue();
        await Assert.That(vertices.Length).IsEqualTo(0);
        var authored = edges.Select(edge => new SubdivisionCrease(edge, 2)).ToArray();
        if (!CatmullClarkSubdivision3d.TryRefine(tube, out var child, authored))
            throw new InvalidOperationException("Each copy must accept a real crease.");
        await Assert.That(child.Creases.Length).IsEqualTo(8);
        await Assert.That(child.Creases.All(c => c.Sharpness == 1)).IsTrue();
        await Assert.That(turn.Partners.SequenceEqual(before)).IsTrue();

        await Assert.That(turn.TryExpandCreaseSelection(tube, [new(8, 0), new(2, 10), new(0, 8)], [14, 8, 8], 0,
            out var erase, out var corners)).IsTrue();
        await Assert.That(erase.SequenceEqual(expected)).IsTrue();
        await Assert.That(corners.SequenceEqual(new[] { 8, 10, 12, 14 })).IsTrue();
    }

    [Test]
    public async Task Should_keep_a_single_fixed_corner_and_follow_its_moving_edges()
    {
        var cage = Panel();
        var turn = Bind(cage);
        await Assert.That(turn.TryExpandCreaseSelection(cage, [new(5, 4), new(4, 3)], [4, 4], 10,
            out var edges, out var vertices)).IsTrue();
        CageEdge[] expected = [new(1, 4), new(3, 4), new(4, 5), new(4, 7)];
        await Assert.That(edges.SequenceEqual(expected)).IsTrue();
        await Assert.That(vertices.SequenceEqual(new[] { 4 })).IsTrue();
        await Assert.That(turn.TryExpandCreaseSelection(cage, [], [8, 2], .5, out var empty, out var orbit)).IsTrue();
        await Assert.That(empty.Length).IsEqualTo(0);
        await Assert.That(orbit.SequenceEqual(new[] { 0, 2, 6, 8 })).IsTrue();
    }

    [Test]
    public async Task Should_check_new_edges_but_accept_erasing_a_missing_crease_on_valid_controls()
    {
        var cage = Panel();
        var turn = Bind(cage);
        await Assert.That(turn.TryExpandCreaseSelection(cage, [new(0, 4)], [], 0, out var removals, out _)).IsTrue();
        await Assert.That(removals.Length).IsEqualTo(4);
        await Refuse(cage, [new(0, 4)], [], double.Epsilon);
        await Refuse(cage, [new(1, 1)], [4], 1);
        await Refuse(cage, [new(-1, 4)], [], 0);
        await Refuse(cage, [new(1, 4)], [9], 0);
        await Refuse(cage, [], [], 1);
        foreach (var value in new[] { -.1, double.NaN, double.PositiveInfinity, Math.BitIncrement(10) })
            await Refuse(cage, [], [0], value);
        var moved = cage.Controls.ToArray();
        moved[0] = new(-1, -1, 1);
        await Refuse(new(moved, cage.Faces), [new(1, 4)], [], 1);

        async Task Refuse(FormControlCage3d input, CageEdge[] picked, int[] ids, double sharpness)
        {
            await Assert.That(turn.TryExpandCreaseSelection(input, picked, ids, sharpness, out var edges, out var corners)).IsFalse();
            await Assert.That(edges.Length).IsEqualTo(0);
            await Assert.That(corners.Length).IsEqualTo(0);
        }
    }

    private static FormControlCage3d Panel() =>
        new([new(-1, -1, 0), new(0, -1, 0), new(1, -1, 0),
             new(-1, 0, 0), default, new(1, 0, 0),
             new(-1, 1, 0), new(0, 1, 0), new(1, 1, 0)],
            [new(0, 1, 4, 3), new(1, 2, 5, 4), new(3, 4, 7, 6), new(4, 5, 8, 7)]);

    private static FormCircularSymmetry3d Bind(FormControlCage3d cage) =>
        FormCircularSymmetry3d.TryDerive(cage, default, new(0, 0, 1), 4, out var symmetry)
            ? symmetry : throw new InvalidOperationException("Missing circular symmetry.");
}
