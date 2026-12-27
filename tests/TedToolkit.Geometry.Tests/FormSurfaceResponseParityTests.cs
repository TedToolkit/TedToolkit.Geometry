// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts engine/src/cmd/forms_prototype.rs::smooth_of_surface_points_moves_the_surface_and_previews_like_any_tool
// and mirror_face_pull_handles_the_complete_cubes_limit_null_mode.

namespace TedToolkit.Geometry.Tests;

internal sealed class FormSurfaceResponseParityTests
{
    [Test]
    public async Task Should_lower_the_limit_point_to_the_average_of_its_four_raised_neighbours()
    {
        var sheet = Create(FormCagePrimitive.Plane, 40, (4, 4, 1));
        var points = sheet.Controls.ToArray();
        var centre = Array.FindIndex(points, p => p.X == 0 && p.Y == 0);
        points[centre] = new(0, 0, 6);
        var bump = new FormControlCage3d(points, sheet.Faces);
        var before = Limits(bump);
        var around = before.Where(p => Math.Abs(p.X) + Math.Abs(p.Y) == 10).ToArray();
        await Assert.That(around.Length).IsEqualTo(4);
        var average = around.Average(p => p.Z);
        await Assert.That(Math.Abs(average - 2d / 3)).IsLessThan(1e-12);
        await Assert.That(before[centre].Z).IsGreaterThan(average + 1);

        await Assert.That(bump.TrySmoothSurfacePoints([centre], 1, out var moves, strength: 1)).IsTrue();
        await Assert.That(moves.Length).IsEqualTo(1);
        await Assert.That(moves[0].Index).IsEqualTo(centre);
        await Assert.That(Math.Abs(moves[0].Position.Z - 1.5)).IsLessThan(1e-12);
        var after = Limits(Apply(bump, moves));
        await Assert.That(Math.Abs(after[centre].Z - average)).IsLessThan(1e-9);
        await Assert.That(bump.Controls[centre].Z).IsEqualTo(6d);
        await Assert.That(bump.TrySmoothSurfacePoints([centre], 1, out _, cornerSharpness:
            points.Select((_, i) => i == centre ? .5 : 0).ToArray())).IsFalse();
    }

    [Test]
    public async Task Should_remove_the_cubes_alternating_mode_and_refuse_an_inconsistent_lift()
    {
        var cube = Create(FormCagePrimitive.Box, 10, (1, 1, 1));
        var surface = Limits(cube);
        var targets = new List<FormControlMove>();
        for (var i = surface.Length - 1; i >= 0; i--)
        {
            var p = surface[i];
            targets.Add(new(i, new(p.X + Math.Sign(p.X), p.Y, p.Z)));
        }

        await Assert.That(cube.TryFitSurfacePoints(targets.ToArray(), 0, out var moves)).IsTrue();
        await Assert.That(moves.Length).IsEqualTo(8);
        var fitted = Limits(Apply(cube, moves));
        for (var i = 0; i < targets.Count; i++)
        {
            var id = targets[i].Index;
            await Assert.That(moves[i].Index).IsEqualTo(id);
            var p = cube.Controls[id];
            await Assert.That(moves[i].Position.OffsetFrom(new(p.X + 2 * Math.Sign(p.X), p.Y, p.Z)).Length).IsLessThan(1e-10);
            await Assert.That(fitted[id].OffsetFrom(targets[i].Position).Length).IsLessThan(1e-9);
        }

        targets[0] = new(targets[0].Index, surface[targets[0].Index]);
        await Assert.That(cube.TryFitSurfacePoints(targets.ToArray(), 0, out var refused)).IsFalse();
        await Assert.That(refused.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_account_for_cross_coupling_and_refuse_invalid_or_excessive_requests()
    {
        var grid = Create(FormCagePrimitive.Plane, 40, (4, 4, 1));
        var points = grid.Controls.ToArray();
        var a = Array.FindIndex(points, p => p.X == 0 && p.Y == 0);
        var b = Array.FindIndex(points, p => p.X == 10 && p.Y == 0);
        FormControlMove[] targets = [new(b, new(10, 0, -1)), new(a, new(0, 0, 1))];
        await Assert.That(grid.TryFitSurfacePoints(targets, 1, out var moves)).IsTrue();
        var fitted = Limits(Apply(grid, moves));
        await Assert.That(Math.Abs(moves[0].Position.Z + 3)).IsLessThan(1e-11);
        await Assert.That(Math.Abs(moves[1].Position.Z - 3)).IsLessThan(1e-11);
        foreach (var target in targets)
            await Assert.That(fitted[target.Index].OffsetFrom(target.Position).Length).IsLessThan(1e-9);

        await Assert.That(grid.TryFitSurfacePoints([targets[0], targets[0]], 1, out _)).IsFalse();
        await Assert.That(grid.TryFitSurfacePoints([new(-1, default)], 1, out _)).IsFalse();
        await Assert.That(grid.TryFitSurfacePoints([new(a, new(double.NaN, 0, 0))], 1, out _)).IsFalse();
        await Assert.That(grid.TryFitSurfacePoints([new(a, new(0, 0, 50_000))], 1, out _)).IsFalse();
        await Assert.That(grid.TryFitSurfacePoints([], 0, out _)).IsFalse();
        await Assert.That(grid.TryFitSurfacePoints(targets, 5, out _)).IsFalse();
        // Empty means all visible vertices. The limit rim rounds the corners,
        // while the centre and its four opposite neighbours are still evenly spaced.
        await Assert.That(grid.TrySmoothSurfacePoints([a], 1, out var unchanged)).IsFalse();
        await Assert.That(unchanged.Length).IsEqualTo(0);
        await Assert.That(grid.TrySmoothSurfacePoints([], 1, out var rim)).IsTrue();
        await Assert.That(rim.Length).IsGreaterThan(0);

        var large = Create(FormCagePrimitive.Plane, 40, (16, 16, 1));
        var picks = large.Controls.ToArray().Select((p, i) => new FormControlMove(i, p)).ToArray();
        await Assert.That(large.TryFitSurfacePoints(picks[..257], 0, out _)).IsFalse();
        await Assert.That(large.TryFitSurfacePoints(picks[..123], 3, out _)).IsFalse();
        await Assert.That(large.TryFitSurfacePoints(picks[..1], 4, out _)).IsFalse();
    }

    [Test]
    public async Task Should_refuse_the_281_moving_points_of_the_bowl_and_accept_256_compatible_targets()
    {
        var flat = Create(FormCagePrimitive.Plane, 160, (16, 16, 1));
        var bowl = new FormControlCage3d(flat.Controls.ToArray().Select(p =>
            new Point3d(p.X, p.Y, (p.X * p.X + p.Y * p.Y) / 100d)).ToArray(), flat.Faces);
        var evaluated = new FormControlCage3d(Limits(bowl), flat.Faces);
        await Assert.That(evaluated.TrySmoothSelection([], out var selection)).IsTrue();
        await Assert.That(selection.Length).IsEqualTo(281);
        await Assert.That(bowl.TrySmoothSurfacePoints([], 1, out var refused)).IsFalse();
        await Assert.That(refused.Length).IsEqualTo(0);

        var picks = Limits(bowl).Take(256).Select((p, id) => new FormControlMove(id, p)).ToArray();
        await Assert.That(bowl.TryFitSurfacePoints(picks, 0, out var moves)).IsTrue();
        await Assert.That(moves.Length).IsEqualTo(256);
        foreach (var move in moves)
            await Assert.That(move.Position).IsEqualTo(bowl.Controls[move.Index]);
    }

    private static FormControlCage3d Apply(FormControlCage3d cage, FormControlMove[] moves)
    {
        var points = cage.Controls.ToArray();
        foreach (var move in moves)
            points[move.Index] = move.Position;
        return new(points, cage.Faces);
    }

    private static FormControlCage3d Create(FormCagePrimitive primitive, double size, (int, int, int) segments)
    {
        if (!FormControlCage3d.TryCreatePrimitive(primitive, new(new(size, size, primitive == FormCagePrimitive.Plane ? 1 : size), segments), out var cage))
            throw new InvalidOperationException("The reference cage was refused.");
        return cage;
    }

    private static Point3d[] Limits(FormControlCage3d cage)
    {
        if (!CatmullClarkSubdivision3d.TryEvaluateLimitVertices(cage, out var points))
            throw new InvalidOperationException("The limit could not be evaluated.");
        return points;
    }
}
