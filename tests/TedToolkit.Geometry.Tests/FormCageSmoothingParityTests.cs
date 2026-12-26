// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-forms/src/form_cage/smooth.rs::tests.

using System.Collections.Immutable;

namespace TedToolkit.Geometry.Tests;

internal sealed class FormCageSmoothingParityTests
{
    private const FormCageSmoothing Smooth = FormCageSmoothing.Smooth;
    private const FormCageSmoothing Even = FormCageSmoothing.EvenOut;

    [Test]
    public async Task Should_remove_a_bump_or_keep_its_height_while_evening_the_spacing()
    {
        var (points, faces) = Grid(3, 3);
        points[4] = new(13, 10, 6);
        var cage = new FormControlCage3d(points, faces);
        await Check(Run(cage, Smooth, [new(4, 1)]), new FormControlMove(4, new(10, 10, 0)));
        await Check(Run(cage, Even, [new(4, 1)]), new FormControlMove(4, new(10, 10, 6)));
        await Check(Run(cage, Even, [new(4, 1)], .5), new FormControlMove(4, new(11.5, 10, 6)));
        await Check(Run(cage, Smooth, [new(4, .5), new(1, 1), new(0, 1)]), new FormControlMove(4, new(11.5, 10, 3)));
        await Check(Run(cage, Smooth, [new(4, 1)], .5, 2), new FormControlMove(4, new(10.75, 10, 1.5)));
        await Check(Run(cage, Smooth, [new(4, 0)]));
        await Assert.That(cage.Controls.SequenceEqual(points)).IsTrue();

        points[4] = new(10, 10, 6);
        await Check(Run(new(points, faces), Even, [new(4, 1)]));
        points[4] = new(10, 10, 1e-9);
        await Check(Run(new(points, faces), Smooth, [new(4, 1)]));
        points[4] = new(10, 10, Math.BitIncrement(1e-9));
        await Check(Run(new(points, faces), Smooth, [new(4, 1)]), new FormControlMove(4, new(10, 10, 0)));
    }

    [Test]
    public async Task Should_read_each_step_from_the_previous_one_in_both_pick_orders()
    {
        var (points, faces) = Grid(4, 3);
        points[5] = new(10, 10, 6);
        var cage = new FormControlCage3d(points, faces);
        foreach (var (a, b) in new[] { (5, 6), (6, 5) })
        {
            FormControlWeight[] selected = [new(a, 1), new(b, 1)];
            await Check(Run(cage, Smooth, selected), new FormControlMove(5, new(10, 10, 0)), new FormControlMove(6, new(20, 10, 1.5)));
            await Check(Run(cage, Smooth, selected, iterations: 2), new FormControlMove(5, new(10, 10, .375)));
        }

        for (var i = 0; i < points.Length; i++)
            points[i] = new(points[i].X, 0, 0);
        points[5] = new(10, 5, 0);
        var flat = new FormControlCage3d(points, faces);
        await Check(Run(flat, Even, [new(5, 1)], iterations: 4));
        await Check(Run(flat, Smooth, [new(5, 1)]), new FormControlMove(5, new(10, 0, 0)));
    }

    [Test]
    [Arguments(FormCageSmoothing.Smooth)]
    [Arguments(FormCageSmoothing.EvenOut)]
    public async Task Should_slide_by_length_on_the_original_crease_and_hold_its_junctions(FormCageSmoothing mode)
    {
        var (points, faces) = Grid(4, 3);
        points[6] = new(14, 10, 3);
        points[7] = new(30, 10, 3);
        var cage = new FormControlCage3d(points, faces);
        CageEdge[] sharp = [new(4, 5), new(6, 5), new(6, 7)];
        FormControlWeight[] moving = [new(6, 1), new(5, 1)];
        await Check(Run(cage, mode, moving, creases: sharp), new FormControlMove(5, new(7.5, 10, 0)),
            new FormControlMove(6, new(19.5, 10, 3)));
        await Check(Run(cage, mode, moving, iterations: 2, creases: sharp),
            new FormControlMove(5, new(10.2, 10, .15)), new FormControlMove(6, new(18.25, 10, 3)));
        await Check(Run(cage, mode, [new(5, 1)], creases: [new(4, 5)]));
        await Check(Run(cage, mode, [new(5, 1)], creases: [new(4, 5), new(5, 6), new(1, 5)]));
    }

    [Test]
    [Arguments(FormCageSmoothing.Smooth)]
    [Arguments(FormCageSmoothing.EvenOut)]
    public async Task Should_hold_a_turn_past_75_degrees_and_slide_over_a_collapsed_rim_segment(FormCageSmoothing mode)
    {
        var (points, faces) = Grid(3, 3);
        foreach (var angle in new[] { 74.9, 75.1, 90, 180 })
        {
            var radians = angle * Math.PI / 180;
            points[2] = new(10 + 5 * Math.Cos(radians), 0, 5 * Math.Sin(radians));
            var result = Run(new(points, faces), mode, [new(1, 1)]);
            if (angle < 75)
                await Check(result, new FormControlMove(1, new(7.5, 0, 0)));
            else
                await Check(result);
        }
        points[1] = points[0];
        points[2] = new(20, 0, 0);
        await Check(Run(new(points, faces), mode, [new(1, 1)]), new FormControlMove(1, new(10, 0, 0)));
    }

    [Test]
    public async Task Should_wrap_the_first_control_back_onto_the_last_edge_of_a_closed_rim()
    {
        static Point3d Circle(double step, double z) =>
            new(20 * Math.Cos(step * Math.PI / 4), 20 * Math.Sin(step * Math.PI / 4), z);

        var points = Enumerable.Range(0, 16).Select(i => Circle(i % 8, i < 8 ? 0 : 5)).ToArray();
        var faces = Enumerable.Range(0, 8).Select(i => new CageQuad(i, (i + 1) % 8, 8 + (i + 1) % 8, 8 + i)).ToArray();
        var all = Enumerable.Range(0, 16).Select(i => new FormControlWeight(i, 1)).ToArray();
        await Check(Run(new(points, faces), Smooth, all, iterations: 5));
        points[8] = Circle(.2, 5);
        var before = 40 * Math.Sin(27 * Math.PI / 180);
        var after = 40 * Math.Sin(18 * Math.PI / 180);
        var expected = points[8].Along(points[15].OffsetFrom(points[8]), (before - after) / (2 * before));
        var moved = Run(new(points, faces), Smooth, all);
        await Assert.That(moved.Select(move => move.Index).SequenceEqual([8, 9, 15])).IsTrue();
        await Assert.That(moved[0].Position.OffsetFrom(expected).Length).IsLessThan(1e-10);
        Array.Fill(points, new Point3d(0, 0, 5), 8, 8);
        await Check(Run(new(points, faces), Smooth, all, iterations: 3));
    }

    [Test]
    public async Task Should_use_each_controls_own_level_and_read_the_coarse_rim_before_it_slides()
    {
        var (grid, _) = Grid(3, 2);
        Point3d[] points = [.. grid, new(5, 0, 0), new(17, 0, 0), new(0, 5, 0), new(5, 5, 0), new(10, 5, 3),
            new(15, 5, 0), new(20, 5, 0), new(5, 10, 0), new(15, 10, 0)];
        points[1] = new(12, 0, 0);
        FormCageSmoothLevel coarse = new([[0, 1, 4, 3], [1, 2, 5, 4]], [], [new(1, 1)]);
        FormCageSmoothLevel fine = new([
            [0, 6, 9, 8], [6, 1, 10, 9], [1, 7, 11, 10], [7, 2, 12, 11],
            [8, 9, 13, 3], [9, 10, 4, 13], [10, 11, 14, 4], [11, 12, 5, 14]],
            [], [new(10, 1), new(7, 1)]);
        var success = FormControlCage3d.TrySmoothControls(points, [coarse, fine], Smooth, 1, 1, out var moved);
        await Assert.That(success).IsTrue();
        await Check(moved, new FormControlMove(1, new(10, 0, 0)), new FormControlMove(7, new(16, 0, 0)),
            new FormControlMove(10, new(10.5, 5, 0)));
        await Reject(points, [fine, coarse, fine]);
    }

    [Test]
    public async Task Should_refuse_bad_weights_geometry_and_limits_without_publishing_partial_results()
    {
        var (points, _) = Grid(3, 3);
        FormCageSmoothLevel level = new([[0, 1, 4]], [], [new(1, 1)]);
        foreach (var iterations in new[] { 0, -1, 101 })
            await Reject(points, [level], iterations: iterations);
        foreach (var strength in new[] { -1d, 0, 1.1, double.NaN, double.PositiveInfinity })
            await Reject(points, [level], strength);
        foreach (var weight in new[] { -1d, 1.1, double.NaN })
            await Reject(points, [level with { Moving = [new(1, weight)] }]);
        foreach (var id in new[] { -1, 9, 1 })
            await Reject(points, [level with { Moving = [new(1, 1), new(id, 0)] }]);
        await Reject(points, [level with { Faces = [[0, 0, 1]] }]);
        await Reject(points, [level with { Faces = [[0, 1, 9]] }]);
        await Reject(points, [level with { Faces = [[0, 1]] }]);
        await Reject(points, [level with { Faces = [default] }]);
        await Reject(points, [level with { Faces = [.. Enumerable.Repeat(level.Faces[0], 30_001)] }]);
        await Reject(points, [level with { CreasedEdges = [.. Enumerable.Repeat(new CageEdge(0, 8), 240_001)] }]);
        await Reject(points, [level with { Moving = [] }, default, default, default, default, default]);
        await Reject([], []);
        await Reject(new Point3d[40_001], []);
        points[0] = new(0, 0, double.NaN);
        await Reject(points, []);
    }

    [Test]
    public async Task Should_reject_a_tangential_step_beyond_the_editable_range_and_validate_the_work_budget()
    {
        var (points, faces) = Grid(3, 3);
        for (var i = 0; i < points.Length; i++)
        {
            var across = .1 * (i % 3);
            points[i] = new(99_999.7 + across, points[i].Y, .1 - across);
        }
        points[4] = points[4] with { Z = 1 };
        var sheet = new FormControlCage3d(points, faces);
        await Assert.That(sheet.TrySmoothControls([new(4, 1)], Even, 1, 1, out var denied)).IsFalse();
        await Assert.That(denied.Length).IsEqualTo(0);
        await Assert.That(Run(sheet, Even, [new(4, .2)]).Length).IsEqualTo(1);

        // Each interior site reads two neighbours and two complete 32-gons for its normal.
        const int columns = 1100;
        var (strip, _) = Grid(columns, 16);
        var polygons = ImmutableArray.CreateBuilder<ImmutableArray<int>>(columns - 1);
        for (var col = 0; col < columns - 1; col++)
        {
            var left = Enumerable.Range(0, 16).Select(row => row * columns + col);
            polygons.Add([.. left, .. left.Reverse().Select(i => i + 1)]);
        }
        var level = new FormCageSmoothLevel(polygons.MoveToImmutable(), [],
            [.. Enumerable.Range(0, strip.Length).Select(i => new FormControlWeight(i, 1))]);
        await Reject(strip, [level], iterations: 99);
        var ok = FormControlCage3d.TrySmoothControls(strip, [level], Smooth, 1, 100, out var same);
        await Assert.That(ok).IsTrue();
        await Check(same);
    }

    private static (Point3d[] Points, CageQuad[] Faces) Grid(int width, int height)
    {
        var points = new Point3d[width * height];
        var faces = new List<CageQuad>();
        for (var i = 0; i < points.Length; i++)
        {
            points[i] = new(i % width * 10, i / width * 10, 0);
            if (i % width < width - 1 && i / width < height - 1)
                faces.Add(new(i, i + 1, i + width + 1, i + width));
        }
        return (points, faces.ToArray());
    }

    private static FormControlMove[] Run(FormControlCage3d cage, FormCageSmoothing mode, FormControlWeight[] moving,
        double strength = 1, int iterations = 1, CageEdge[]? creases = null)
    {
        if (!cage.TrySmoothControls(moving, mode, strength, iterations, out var result, creases ?? []))
            throw new InvalidOperationException("A valid smoothing operation was refused.");
        return result;
    }

    private static async Task Check(FormControlMove[] actual, params FormControlMove[] expected)
    {
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var i = 0; i < actual.Length; i++)
        {
            await Assert.That(actual[i].Index).IsEqualTo(expected[i].Index);
            await Assert.That(actual[i].Position.OffsetFrom(expected[i].Position).Length).IsLessThan(1e-10);
        }
    }

    private static async Task Reject(Point3d[] points, FormCageSmoothLevel[] levels, double strength = 1, int iterations = 1)
    {
        await Assert.That(FormControlCage3d.TrySmoothControls(points, levels, Even, strength, iterations, out var moved)).IsFalse();
        await Assert.That(moved.Length).IsEqualTo(0);
    }
}
