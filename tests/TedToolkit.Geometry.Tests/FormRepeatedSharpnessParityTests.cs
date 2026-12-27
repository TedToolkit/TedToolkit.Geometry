// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-forms/src/make_symmetric/tests.rs::a_circular_repeat_copies_the_creases_of_the_kept_sector.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormRepeatedSharpnessParityTests
{
    [Test]
    public async Task Should_let_the_kept_column_decide_the_rim_and_corner_creases_before_subdivision()
    {
        var tube = Tube();
        // Outer top rim, control IDs 16..23, advancing by 45° from +X.
        SubdivisionCrease[] authored = [new(new(17, 18), 2), new(new(18, 19), 5)];
        var original = new double[tube.Controls.Length];
        original[18] = 2;
        original[21] = 5;
        foreach (var (keep, edge, corner) in new (int? Keep, double Edge, double Corner)[]
                 { (18, 5, 2), (17, 2, 0), (19, 5, 0), (null, 5, 5), (22, 0, 0) })
        {
            var projection = Repeat(tube, 8, keep);
            await Assert.That(projection.TryRepeatSharpness(authored, original, out var edges, out var corners)).IsTrue();
            await Assert.That(edges.Length).IsEqualTo(edge == 0 ? 0 : 8);
            await Assert.That(corners.Length).IsEqualTo(48);
            for (var i = 0; i < 8; i++)
            {
                var station = 16 + i;
                var next = 16 + (i + 1) % 8;
                var match = edges.SingleOrDefault(row => row.Vertices.Key == new CageEdge(station, next).Key);
                await Assert.That(match.Sharpness).IsEqualTo(edge);
                await Assert.That(corners[station]).IsEqualTo(corner);
            }
            await Assert.That(corners.Where((_, id) => id is < 16 or >= 24).All(v => v == 0)).IsTrue();
            if (!projection.Cage.TryBuildLevelLayout([], out var layout, creases: edges.AsSpan(),
                    cornerSharpness: corners.AsSpan()))
                throw new InvalidOperationException("Repeated constraints must replay.");
            await Assert.That(projection.Symmetry.TryRebindRefined(layout, out _)).IsTrue();
        }
        await Assert.That(original[21]).IsEqualTo(5d);
        await Assert.That(authored[0].Sharpness).IsEqualTo(2d);
    }

    [Test]
    public async Task Should_score_unmarked_images_before_taking_the_maximum_across_ties()
    {
        // A four-sector repeat retains two adjacent columns on an eight-sided
        // rim. Edge 16–17 has two kept ends. Its sharper turned copy loses.
        var projected = Repeat(Tube(), 4, 16);
        await Assert.That(projected.Kept[16] && projected.Kept[17]).IsTrue();
        SubdivisionCrease[] written = [new(new(19, 18), 10), new(new(17, 16), .25)];
        await Assert.That(projected.TryRepeatSharpness(written, [], out var creases, out var corners)).IsTrue();
        CageEdge[] repeated = [new(16, 17), new(18, 19), new(20, 21), new(22, 23)];
        await Assert.That(creases.Select(c => c.Vertices).SequenceEqual(repeated)).IsTrue();
        await Assert.That(creases.All(c => c.Sharpness == .25)).IsTrue();
        await Assert.That(corners.All(value => value == 0)).IsTrue();
        await Assert.That(projected.TryRepeatSharpness(written.AsSpan(0, 1), [], out var erased, out _)).IsTrue();
        await Assert.That(erased.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_leave_the_original_direction_and_order_if_the_entire_map_already_repeats()
    {
        var projection = Repeat(Tube(), 8, 18);
        var pending = Enumerable.Range(0, 8).Reverse().Select(i =>
            new SubdivisionCrease(new(16 + (i + 1) % 8, 16 + i), 4)).ToArray();
        await Assert.That(projection.TryRepeatSharpness(pending, [], out var same, out _)).IsTrue();
        await Assert.That(same.SequenceEqual(pending)).IsTrue();

        // The pin treats an authored zero as a row when comparing maps.
        // Dropping it makes the map change and regenerates sorted pairs.
        await Assert.That(projection.TryRepeatSharpness([.. pending, new(new(0, 8), 0)], [],
            out var sorted, out _)).IsTrue();
        await Assert.That(sorted.Length).IsEqualTo(8);
        await Assert.That(sorted[0]).IsEqualTo(new SubdivisionCrease(new(16, 17), 4));
        await Assert.That(sorted[1]).IsEqualTo(new SubdivisionCrease(new(16, 23), 4));
        await Assert.That(sorted[^1]).IsEqualTo(new SubdivisionCrease(new(22, 23), 4));
    }

    [Test]
    public async Task Should_hold_the_pole_in_its_own_orbit_and_copy_only_the_incident_radial_constraints()
    {
        if (!FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (2, 2, 1)), out var panel))
            throw new InvalidOperationException("Missing square panel.");
        var spoke = panel.Faces[0].B;
        var centre = panel.Faces[0].C;
        var turn = Repeat(panel, 4, spoke);
        var input = new double[panel.Controls.Length];
        input[centre] = 1.5;
        input[spoke] = 7;
        await Assert.That(turn.TryRepeatSharpness([new(new(spoke, centre), 9)], input, out var edges, out var corners)).IsTrue();
        await Assert.That(corners[centre]).IsEqualTo(1.5);
        await Assert.That(corners.Count(c => c == 7)).IsEqualTo(4);
        await Assert.That(edges.Length).IsEqualTo(4);
        await Assert.That(edges.All(c => c.Vertices.Start == centre || c.Vertices.End == centre)).IsTrue();
    }

    [Test]
    public async Task Should_refuse_invalid_or_ambiguous_source_rows_even_in_a_discarded_sector()
    {
        var made = Repeat(Tube(), 8, 16);
        foreach (var invalid in new[] { -1d, Math.BitIncrement(10d), double.NaN, double.PositiveInfinity })
        {
            var bad = new double[made.Cage.Controls.Length];
            bad[21] = invalid;
            await Assert.That(made.TryRepeatSharpness([], bad, out _, out _)).IsFalse();
            await Assert.That(made.TryRepeatSharpness([new(new(21, 22), invalid)], [], out _, out _)).IsFalse();
        }
        await Assert.That(made.TryRepeatSharpness([], new double[47], out _, out _)).IsFalse();
        await Assert.That(made.TryRepeatSharpness([new(new(17, 18), 2), new(new(18, 17), 5)], [],
            out var rejected, out var corners)).IsFalse();
        await Assert.That(rejected.IsEmpty).IsTrue();
        await Assert.That(corners.IsEmpty).IsTrue();
        await Assert.That(made.TryRepeatSharpness([new(new(16, 18), 4)], [], out _, out _)).IsFalse();
        await Assert.That(made.TryRepeatSharpness([new(new(0, 0), 4)], [], out _, out _)).IsFalse();
        await Assert.That(made.TryRepeatSharpness([new(new(-1, 8), 4)], [], out _, out _)).IsFalse();
        await Assert.That(made.TryRepeatSharpness([new(new(1, 48), 4)], [], out _, out _)).IsFalse();
        var lost = made with { Kept = made.Kept.SetItem(16, false) };
        await Assert.That(lost.TryRepeatSharpness([], [], out _, out _)).IsFalse();
        var duplicate = made with { Kept = made.Kept.SetItem(17, true) };
        await Assert.That(duplicate.TryRepeatSharpness([], [], out _, out _)).IsFalse();
    }

    private static FormControlCage3d Tube() =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Tube, new(new(40, 40, 30), (2, 2, 1), 20, 12), out var tube)
            ? tube : throw new InvalidOperationException("Missing tube.");

    private static FormCircularProjection3d Repeat(FormControlCage3d cage, int sectors, int? keep = null) =>
        FormCircularSymmetry3d.Project(cage, default, new(0, 0, 1), sectors, out var made, out _, keep, 1e-6)
            == FormCircularProjectionStatus.Success && made is not null ? made :
            throw new InvalidOperationException("Missing repeated net.");
}
