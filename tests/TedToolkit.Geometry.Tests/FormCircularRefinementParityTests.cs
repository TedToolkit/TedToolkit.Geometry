// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype.rs::tests::circular_symmetry_drives_creases_extrusion_and_refinement_around_the_axis
// and engine/src/forms_prototype/symmetry.rs::refine_symmetric.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCircularRefinementParityTests
{
    /// <summary>Checks the four annular cap copies of the tube and their four additional active leaves.</summary>
    [Test]
    public async Task Should_keep_the_chart_direction_on_the_four_caps_of_the_authored_tube()
    {
        var cage = Tube();
        var symmetry = Bind(cage, 4);
        // Top annulus, segment one of eight, with its outer ends above Y=1
        // and both inner and outer ends within |X| < 15.
        var ids = new[] { 34, 38, 42, 46 };
        await Assert.That(symmetry.TryPlanFaceRefinement(cage, [34], 2, 1, out var edits)).IsTrue();
        await Assert.That(edits.Select(e => e.Face).SequenceEqual(ids)).IsTrue();
        await Assert.That(edits.All(e => e.CountU == 2 && e.CountV == 1)).IsTrue();
        await Assert.That(edits.Sum(e => e.CountU * e.CountV - 1)).IsEqualTo(4);
        await Assert.That(cage.Faces.Length).IsEqualTo(48);
    }

    /// <summary>Checks a chart exchange on each quarter turn and the count-group order used for applying the plan.</summary>
    [Test]
    public async Task Should_follow_each_first_edge_and_take_per_axis_maxima_for_overlapping_requests()
    {
        var sheet = Panel(2);
        var symmetry = Bind(sheet, 4);
        await Assert.That(symmetry.TryPlanFaceRefinement(sheet, [0], 4, 1, out var horizontal)).IsTrue();
        await Check(horizontal, new(1, 1, 4), new(2, 1, 4), new(0, 4, 1), new(3, 4, 1));
        await Assert.That(symmetry.TryPlanFaceRefinement(sheet, [1], 1, 4, out var vertical)).IsTrue();
        await Check(vertical, horizontal);
        await Assert.That(symmetry.TryPlanFaceRefinement(sheet, [0, 3], 4, 1, out var opposite)).IsTrue();
        await Check(opposite, horizontal);
        await Assert.That(symmetry.TryPlanFaceRefinement(sheet, [1, 0], 2, 4, out var both)).IsTrue();
        await Check(both, new(0, 4, 4), new(1, 4, 4), new(2, 4, 4), new(3, 4, 4));
        await Assert.That(symmetry.TryPlanFaceRefinement(sheet, [0, 1], 2, 4, out var reverse)).IsTrue();
        await Check(reverse, both);
    }

    /// <summary>Combines requests from all four orientations of one self-mapped square.</summary>
    [Test]
    public async Task Should_merge_a_stabilized_face_without_losing_a_perpendicular_split()
    {
        var square = Panel(1);
        var quarter = Bind(square, 4);
        await Assert.That(quarter.TryPlanFaceRefinement(square, [0], 1, 2, out var one)).IsTrue();
        await Check(one, new FormFaceRefinement(0, 2, 2));
        var half = Bind(square, 2);
        await Assert.That(half.TryPlanFaceRefinement(square, [0], 1, 2, out var reversed)).IsTrue();
        await Check(reversed, new FormFaceRefinement(0, 1, 2));
    }

    /// <summary>Exercises powers of two, distinct picks, inactive indices and the cumulative root-plus-children guard.</summary>
    [Test]
    public async Task Should_return_an_empty_plan_when_counts_or_face_slots_are_out_of_range()
    {
        var grid = Panel(8);
        var symmetry = Bind(grid, 4);
        foreach (var (u, v) in new[] { (0, 2), (2, -1), (1, 1), (3, 4), (2, 32), (16, 15) })
            await Refuse(symmetry, grid, [0], u, v);
        await Refuse(symmetry, grid, [], 2, 2);
        await Refuse(symmetry, grid, [0, 0], 2, 1);
        await Refuse(symmetry, grid, [0, -1], 2, 1);
        await Refuse(symmetry, grid, [grid.Faces.Length], 2, 1);
        await Refuse(symmetry, Panel(2), [0], 2, 1);
        var all = Enumerable.Range(0, 64).ToArray();
        await Refuse(symmetry, grid, all, 16, 16);
        await Assert.That(symmetry.TryPlanFaceRefinement(grid, all, 8, 8, out var ok)).IsTrue();
        await Assert.That(ok.Length).IsEqualTo(64);

        static async Task Refuse(FormCircularSymmetry3d turn, FormControlCage3d host, int[] picks, int u, int v)
        {
            await Assert.That(turn.TryPlanFaceRefinement(host, picks, u, v, out var plan)).IsFalse();
            await Assert.That(plan.Length).IsEqualTo(0);
        }
    }

    private static async Task Check(FormFaceRefinement[] actual, params FormFaceRefinement[] expected) =>
        await Assert.That(actual.SequenceEqual(expected)).IsTrue();

    private static FormControlCage3d Tube() =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Tube, new(new(40, 40, 30), (2, 2, 1), 20, 12), out var tube)
            ? tube : throw new InvalidOperationException("Expected an eight-sided tube.");

    private static FormControlCage3d Panel(int spans) =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (spans, spans, 1)), out var cage)
            ? cage : throw new InvalidOperationException("Expected a square chart.");

    private static FormCircularSymmetry3d Bind(FormControlCage3d cage, int sectors) =>
        FormCircularSymmetry3d.TryDerive(cage, default, new(0, 0, 1), sectors, out var symmetry)
            ? symmetry : throw new InvalidOperationException("Missing circular symmetry.");
}
