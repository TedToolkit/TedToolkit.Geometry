// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays feature-forms/src/lib.rs::refined_weld_rims_pair_opposite_owner_winding_without_rebasing_sculpt
// and smooth.rs::a_control_stays_where_the_form_shows_its_rim_or_crease_along_other_edges_than_its_level.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormLevelReplayParityTests
{
    [Test]
    public async Task Should_place_the_first_path_of_the_sculpted_half_before_welding()
    {
        var half = new FormControlCage3d(
            [new(-4, -4, -5), new(4, -4, -5), new(4, 4, -5), new(-4, 4, -5),
             new(-4, -4, 0), new(4, -4, 0), new(4, 4, 0), new(-4, 4, 0)],
            [new(0, 1, 5, 4), new(1, 2, 6, 5), new(2, 3, 7, 6), new(3, 0, 4, 7), new(3, 2, 1, 0)]);
        // Eight old vertices, twelve edges, then five face centres. The
        // lower cap is the fifth face; its detail belongs to level one.
        FormCageLevel[] levels = [default, new([new(24, new(0, 0, .25))]), default];
        var before = Replay(half, 0, levels);
        var first = Replay(half, 1, levels);
        await Assert.That(before.Controls[0]).IsEqualTo(new Point3d(-4, -4, -5));
        await Assert.That(first.Controls[24]).IsEqualTo(new Point3d(0, 0, -4.75));
        await Assert.That(first.Faces[0].SequenceEqual([0, 8, 20, 11])).IsTrue();
        await Assert.That(first.Faces[2].SequenceEqual([5, 10, 20, 9])).IsTrue();
        var second = Replay(half, 2, levels);
        await Assert.That(second.Faces.Length).IsEqualTo(80);
        await Assert.That(second.Controls[5]).IsEqualTo(new Point3d(2.75, -2.75, 0));
        await Assert.That(second.Controls[10]).IsEqualTo(new Point3d(0, -3.75, 0));
        await Assert.That(second.Controls[4]).IsEqualTo(new Point3d(-2.75, -2.75, 0));
        await Assert.That(second.Controls[24].Z > Replay(half, 2, [default, default, default]).Controls[24].Z).IsTrue();
        await Assert.That(half.Controls[0]).IsEqualTo(before.Controls[0]);
    }

    [Test]
    public async Task Should_turn_only_the_two_middle_children_of_a_permanent_row_at_the_second_level()
    {
        var grid = Panel(4);
        var row = Enumerable.Range(0, 4).Select(i =>
            new SubdivisionCrease(new(At(grid.Controls, 10 * i - 20, 0), At(grid.Controls, 10 * i - 10, 0)), 10)).ToArray();
        var origin = At(grid.Controls, 0, 0);
        var split = Replay(grid, 1, [default, default], row);
        var left = At(split.Controls.AsSpan(), -5, 0);
        var right = At(split.Controls.AsSpan(), 5, 0);
        var below = At(split.Controls.AsSpan(), 0, -5);
        var above = At(split.Controls.AsSpan(), 0, 5);
        var turn = new FormLevelSharpness([new(new(origin, left), 0), new(new(right, origin), 0),
            new(new(origin, below), 10), new(new(above, origin), 10)]);
        FormCageLevel[] levels = [default, new(Sharpness: turn)];
        var coarse = Replay(grid, 0, levels, row);
        var fine = Replay(grid, 1, levels, row);
        await Assert.That(coarse.Creases.SequenceEqual(row)).IsTrue();
        await Assert.That(fine.Creases.Length).IsEqualTo(8);
        await Assert.That(fine.Creases.All(c => c.Sharpness == 10 && c.Vertices.Start < c.Vertices.End)).IsTrue();
        var near = fine.Creases.Where(c => c.Vertices.Start == origin || c.Vertices.End == origin).ToArray();
        await Assert.That(near.Length).IsEqualTo(2);
        foreach (var edge in near)
        {
            var other = edge.Vertices.Start == origin ? edge.Vertices.End : edge.Vertices.Start;
            await Assert.That(other == below || other == above).IsTrue();
        }

        static int At(ReadOnlySpan<Point3d> points, int x, int y)
        {
            for (var i = 0; i < points.Length; i++)
                if (points[i].X == x && points[i].Y == y)
                    return i;
            throw new InvalidOperationException("Missing crease station.");
        }
    }

    [Test]
    public async Task Should_apply_the_corner_before_the_step_and_the_child_displacement_after_it()
    {
        var panel = Square();
        FormCageLevel[] levels =
        [
            new([new(0, new(0, 0, 4))], new(Corners: [new(0, 2.5)])),
            new([new(8, new(0, 0, 2))], new(Corners: [new(0, 0), new(8, 10)])),
            default
        ];
        SubdivisionCrease[] creases = [new(new(3, 0), 2.5), new(new(2, 1), 1)];
        var first = Replay(panel, 1, levels, creases);
        await Assert.That(first.Controls[0].Z).IsEqualTo(4d);
        await Assert.That(first.Controls[8]).IsEqualTo(new Point3d(1, 1, 3));
        await Assert.That(first.CornerSharpness[0]).IsEqualTo(0d);
        await Assert.That(first.CornerSharpness[8]).IsEqualTo(10d);
        // A level-zero corner-only override normalizes the inherited (3,0).
        await Assert.That(first.Creases.SequenceEqual([new SubdivisionCrease(new(0, 7), 1.5), new SubdivisionCrease(new(3, 7), 1.5)])).IsTrue();
        var second = Replay(panel, 2, levels, creases);
        await Assert.That(second.Controls[8]).IsEqualTo(first.Controls[8]);
        await Assert.That(second.Controls[0].Z).IsEqualTo(3.5);
        await Assert.That(second.Creases.Length).IsEqualTo(4);
        await Assert.That(second.Creases.All(c => c.Sharpness == .5)).IsTrue();
        await Assert.That(second.CornerSharpness[8]).IsEqualTo(10d);
    }

    [Test]
    public async Task Should_leave_future_details_unread_and_reject_invalid_levels_without_partial_results()
    {
        var panel = Square();
        FormCageLevel[] late = [default, new([new(9, default)])];
        await Assert.That(Replay(panel, 0, late).Faces.Length).IsEqualTo(1);
        await Refuse(panel, 1, late);
        await Refuse(panel, 1, [default]);
        await Refuse(panel, -1, [default]);
        await Refuse(panel, 0, []);
        await Refuse(panel, 0, new FormCageLevel[6]);
        await Refuse(panel, 0, [new([new(0, default), new(0, default)])]);
        await Refuse(panel, 0, [new([new(1, new(double.NaN, 0, 0))])]);
        await Refuse(panel, 0, [new([new(1, new(99_999, 0, 0))])]);
        await Refuse(panel, 0, [new(Sharpness: new([new(new(0, 2), 0)]))]);
        await Refuse(panel, 0, [new(Sharpness: new([new(new(0, 1), 2), new(new(1, 0), 0)]))]);
        await Refuse(panel, 0, [new(Sharpness: new(Corners: [new(0, 5), new(0, 0)]))]);
        await Refuse(panel, 0, [new(Sharpness: new(Corners: [new(4, 0)]))]);
        await Refuse(panel, 0, [new(Sharpness: new(Corners: [new(0, double.NaN)]))]);
        await Refuse(panel, 0, [new(Sharpness: new([new(new(0, 1), double.PositiveInfinity)]))]);
        await Refuse(panel, 0, [new(Sharpness: new([new(new(0, 1), 0)]))], [new(new(1, 0), 11)]);
        await Refuse(panel, 0, [default], corners: [1]);
        await Refuse(panel, 0, [default], corners: [0, 0, 0, -1]);
        await Refuse(new([new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [new(0, 1, 2, 2)]), 0, [default]);
        await Refuse(new([new(100_001, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)], [new(0, 1, 2, 3)]),
            0, [new([new(0, new(-1, 0, 0))])]);
        await Assert.That(panel.Controls[1]).IsEqualTo(new Point3d(2, 0, 0));
    }

    [Test]
    public async Task Should_bound_only_the_requested_steps_and_poll_cancellation()
    {
        var large = Panel(11);
        var levels = new FormCageLevel[5];
        // 11² × 4⁴ = 30,976 faces, though the preceding cage is editable.
        await Refuse(large, 4, levels);
        await Assert.That(Replay(large, 1, levels).Faces.Length).IsEqualTo(484);
        // With disjoint quads the 40,000-control limit binds before the face cap.
        var points = new Point3d[4 * 4_500];
        var faces = Enumerable.Range(0, 4_500).Select(i => new CageQuad(4 * i, 4 * i + 1, 4 * i + 2, 4 * i + 3)).ToArray();
        await Refuse(new(points, faces), 1, [default, default]);
        await Assert.That(Replay(Square(), 4, levels).Controls.Length).IsEqualTo(289);
        await Assert.That(() => Square().TryReplayLevels(1, levels, out _, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static FormControlCage3d Panel(int size) =>
        FormControlCage3d.TryCreatePrimitive(FormCagePrimitive.Plane, new(new(40, 40, 1), (size, size, 1)), out var cage)
            ? cage : throw new InvalidOperationException("The sheet fixture must fit.");

    private static FormControlCage3d Square() =>
        new([new(0, 0, 0), new(2, 0, 0), new(2, 2, 0), new(0, 2, 0)], [new(0, 1, 2, 3)]);

    private static CatmullClarkRefinement Replay(FormControlCage3d panel, int depth, FormCageLevel[] levels,
        SubdivisionCrease[]? creases = null) =>
        panel.TryReplayLevels(depth, levels, out var result, creases) ? result : throw new InvalidOperationException("Replay refused.");

    private static async Task Refuse(FormControlCage3d panel, int depth, FormCageLevel[] levels,
        SubdivisionCrease[]? creases = null, double[]? corners = null)
    {
        var accepted = panel.TryReplayLevels(depth, levels, out var result, creases, corners);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
    }
}
