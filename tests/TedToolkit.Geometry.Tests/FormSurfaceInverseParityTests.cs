// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/forms_prototype.rs::surface_inverse, cmd/forms_prototype/pull.rs::levers,
// and cmd/forms_prototype.rs::smooth_of_surface_points_moves_the_surface_and_previews_like_any_tool.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormSurfaceInverseParityTests
{
    [Test]
    public async Task Should_reuse_the_limit_response_for_corrections_after_a_surface_smooth()
    {
        var plane = Panel(4);
        var points = plane.Controls.ToArray();
        var center = At(plane, 0, 0);
        points[center] = new(0, 0, 6);
        var lifted = new FormControlCage3d(points, plane.Faces);
        await Assert.That(lifted.TrySmoothSurfacePoints([center], 1, out var moves, strength: 1)).IsTrue();
        await Assert.That(moves.Single().Position.Z).IsEqualTo(1.5).Within(1e-12);

        // Reuse the ordered response after the fit. A regular control has
        // a 4/9 effect on its own limit and a 1/9 effect on each neighbour.
        points[center] = moves[0].Position;
        var edit = new FormControlCage3d(points, plane.Faces);
        await Assert.That(edit.TryGetSurfaceInverse([center], 1, out var inverse)).IsTrue();
        await CheckRow(inverse, 0, 9d / 4, 0, 0);
        FormControlMove[] rest = [new(center, default)];
        var lift = FormTargetPull.Lever(rest, [new(center, new(0, 0, 1))], inverse);
        await Assert.That(lift.Single().Index).IsEqualTo(center);
        await Assert.That(lift[0].Offset.Z).IsEqualTo(2.25).Within(1e-12);
        points[center] = new(0, 0, points[center].Z + lift[0].Offset.Z);
        var corrected = Limits(new(points, plane.Faces));
        await Assert.That(corrected[center].Z).IsEqualTo(1 + 2d / 3).Within(1e-12);
        await Assert.That(corrected[At(plane, 10, 0)].Z).IsEqualTo(3.75 / 9).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_the_original_pick_order_and_combine_partner_displacements_by_column()
    {
        var plane = Panel(4);
        var center = At(plane, 0, 0);
        var east = At(plane, 10, 0);
        int[] selection = [east, center];
        await Assert.That(plane.TryGetSurfaceInverse(selection, 1, out var inverse)).IsTrue();
        selection[0] = -1;
        await Assert.That(inverse.Indices.SequenceEqual(new[] { east, center })).IsTrue();
        await CheckRow(inverse, 0, 2.4, -.6, 0);
        await CheckRow(inverse, 1, -.6, 2.4, 0);
        FormControlMove[] rest = [new(center, default), new(east, default)];
        var shifts = FormTargetPull.Lever(rest,
            [new(east, new(0, 2, -1)), new(center, new(0, 0, 1)), new(999, new(1, 1, 1))], inverse);
        await Assert.That(shifts.Select(s => s.Index).SequenceEqual(new[] { center, east })).IsTrue();
        await Assert.That(shifts[0].Offset.Subtract(new(0, -1.2, 3)).Length).IsLessThan(1e-10);
        await Assert.That(shifts[1].Offset.Subtract(new(0, 4.8, -3)).Length).IsLessThan(1e-10);

        var basePoints = Limits(plane);
        FormControlMove[] targets =
        [
            new(east, basePoints[east].Along(new(0, 2, -1), 1)),
            new(center, basePoints[center].Along(new(0, 0, 1), 1))
        ];
        await Assert.That(plane.TryFitSurfacePoints(targets, 1, out var fitted)).IsTrue();
        foreach (var shift in shifts)
        {
            var want = fitted.Single(m => m.Index == shift.Index);
            var corrected = plane.Controls[shift.Index].Along(shift.Offset, 1);
            await Assert.That(corrected.OffsetFrom(want.Position).Length).IsLessThan(1e-10);
        }
    }

    [Test]
    public async Task Should_keep_an_asymmetric_response_and_the_fourth_unit_edit_after_a_complete_batch()
    {
        var plane = Panel(2);
        var inside = At(plane, 0, 0);
        var bottom = At(plane, 0, -20);
        var left = At(plane, -20, -20);
        var right = At(plane, 20, 20);
        await Assert.That(plane.TryGetSurfaceInverse([inside, bottom, left, right], 0, out var inverse)).IsTrue();
        // Boundary limit rows have diagonal 4/6 and connect only along the rim.
        // The centre sees the bottom with 1/9 and either diagonal with 1/36.
        await CheckRow(inverse, 0, 2.25, -.375, 0, -3d / 32, 0, 0);
        await CheckRow(inverse, 1, 0, 1.6, -.4, 0, 0, 0);
        await CheckRow(inverse, 2, 0, -.4, 1.6, 0, 0, 0);
        await CheckRow(inverse, 3, 0, 0, 0, 1.5, 0, 0);
        var pull = FormTargetPull.Lever([new(right, default)], [new(right, new(1, 0, 0))], inverse);
        await Assert.That(pull.Select(p => p.Index).SequenceEqual(new[] { inside, right })).IsTrue();
        await Assert.That(pull[0].Offset.X).IsEqualTo(-3d / 32).Within(1e-12);
        await Assert.That(pull[1].Offset.X).IsEqualTo(1.5).Within(1e-12);
    }

    [Test]
    public async Task Should_refuse_a_cube_null_mode_even_after_a_compatible_fit_and_recheck_the_masks()
    {
        var box = Create(FormCagePrimitive.Box, 1);
        var ids = Enumerable.Range(0, 8).Reverse().ToArray();
        var surface = Limits(box);
        var lift = ids.Select(i => new FormControlMove(i, surface[i].Along(new(0, 0, 1), 1))).ToArray();
        await Assert.That(box.TryFitSurfacePoints(lift, 0, out var compatible)).IsTrue();
        await Assert.That(compatible.Length).IsEqualTo(8);
        await Assert.That(box.TryGetSurfaceInverse(ids, 0, out var refused)).IsFalse();
        await Assert.That(refused.Indices.IsDefault && refused.Shares.IsDefault).IsTrue();

        var corners = Enumerable.Repeat(10d, 8).ToArray();
        await Assert.That(box.TryGetSurfaceInverse(ids, 1, out var fixedCorners, cornerSharpness: corners)).IsTrue();
        for (var i = 0; i < ids.Length; i++)
            await CheckRow(fixedCorners, i, Enumerable.Range(0, 9).Select(j => i == j ? 1d : 0d).ToArray());
        var plane = Panel(4);
        var middle = At(plane, 0, 0);
        SubdivisionCrease[] creases =
            [new(new(At(plane, -10, 0), middle), 10), new(new(middle, At(plane, 10, 0)), 10)];
        await Assert.That(plane.TryGetSurfaceInverse([middle], 1, out var ruled, creases)).IsTrue();
        await CheckRow(ruled, 0, 1.5, 0, 0);
        await Assert.That(plane.TryGetSurfaceInverse([middle], 1, out var smooth)).IsTrue();
        await CheckRow(smooth, 0, 2.25, 0, 0);
    }

    [Test]
    public async Task Should_refuse_a_bad_selection_or_preview_without_publishing_partial_rows()
    {
        var plane = Panel(4);
        await Refuse(plane, [], 1);
        await Refuse(plane, [-1], 1);
        await Refuse(plane, [0, plane.Controls.Length], 1);
        await Refuse(plane, [1, 2, 1], 1);
        await Refuse(plane, [1], -1);
        await Refuse(plane, [1], 5);
        await Assert.That(plane.TryGetSurfaceInverse([1], 0, out _, cornerSharpness: [1])).IsFalse();
        await Assert.That(plane.TryGetSurfaceInverse([1], 0, out _, [new(new(1, 1), 10)])).IsFalse();
        var large = Panel(16);
        await Refuse(large, Enumerable.Range(0, 257).ToArray(), 0);
        await Refuse(large, Enumerable.Range(0, 123).ToArray(), 3);
        await Refuse(large, [0], 4);

        static async Task Refuse(FormControlCage3d cage, int[] ids, int levels)
        {
            await Assert.That(cage.TryGetSurfaceInverse(ids, levels, out var missing)).IsFalse();
            await Assert.That(missing.Shares.IsDefault && missing.Indices.IsDefault).IsTrue();
        }
    }

    private static async Task CheckRow(FormPullInverse inverse, int row, params double[] expected)
    {
        var actual = inverse.Shares[row];
        await Assert.That(actual.Length).IsEqualTo(expected.Length);
        for (var j = 0; j < actual.Length; j++)
            await Assert.That(actual[j]).IsEqualTo(expected[j]).Within(1e-11);
    }

    private static int At(FormControlCage3d cage, double x, double y)
    {
        for (var i = 0; i < cage.Controls.Length; i++)
            if (cage.Controls[i].X == x && cage.Controls[i].Y == y)
                return i;
        throw new InvalidOperationException("Missing station on the panel.");
    }

    private static FormControlCage3d Panel(int spans) => Create(FormCagePrimitive.Plane, spans);

    private static FormControlCage3d Create(FormCagePrimitive kind, int spans)
    {
        if (!FormControlCage3d.TryCreatePrimitive(kind, new(new(40, 40, 40), (spans, spans, 1)), out var cage))
            throw new InvalidOperationException("Expected an authored cage.");
        return cage;
    }

    private static Point3d[] Limits(FormControlCage3d cage)
    {
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(cage, out var points))
            throw new InvalidOperationException("The limit could not be evaluated.");
        return points;
    }
}
