// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays solidcore-forms/src/form_limit.rs enclosure, center and place-weight controls.

namespace TedToolkit.Geometry.Tests;

internal sealed class LimitCellParityTests
{
    [Test]
    public async Task Should_enclose_both_halves_on_the_authored_regular_chart_and_replay_their_middle_weights()
    {
        var grid = Grid();
        var source = new FormLimitCage(grid, grid.Controls.ToArray(), 0, [], []);
        var patch = source.Cell(5);
        await Assert.That(patch.IsPatch).IsTrue();
        await Assert.That(patch.Bend()).IsLessThan(1e-12);
        await Assert.That(patch.Center().OffsetFrom(new(4.5, 1.5, 0)).Length).IsLessThan(1e-12);
        await Assert.That(source.Cell(0).IsPatch).IsFalse();
        var halves = patch.Split(1e-9);
        await Assert.That(halves.Length).IsEqualTo(2);
        await Assert.That(halves[0].Center().X).IsEqualTo(3.75).Within(1e-12);
        await Assert.That(halves[1].Center().X).IsEqualTo(5.25).Within(1e-12);
        foreach (var half in halves)
        {
            await Assert.That(half.Error > patch.Error && half.Error < 1e-10).IsTrue();
            await Assert.That(source.OriginalCenter(half).OffsetFrom(half.Center()).Length).IsLessThan(1e-11);
        }
        var corners = source.Cell(0).Split(1e-9);
        await Assert.That(corners.Length).IsEqualTo(4);
        await Assert.That(corners[2].IsPatch).IsTrue();
        await Assert.That(corners[0].IsPatch).IsFalse();
        await Assert.That(source.Components([0, 1, 6]).SequenceEqual([0, 6])).IsTrue();
        await Assert.That(source.RingPoints([5]).Length).IsEqualTo(16);
    }

    [Test]
    public async Task Should_place_an_extraordinary_middle_at_the_limit_of_the_whole_refined_cage()
    {
        var cage = Fan();
        SubdivisionCrease[] edges = [new(new(0, 1), 10), new(new(0, 3), 1.5), new(new(0, 7), .4)];
        var corners = new double[cage.Controls.Length];
        corners[3] = 10;
        corners[7] = .7;
        var source = new FormLimitCage(cage, cage.Controls.ToArray(), 0, edges, corners);
        if (!CatmullClarkSubdivision3d.TryRefine(cage, out var step, edges, corners) ||
            !CatmullClarkSubdivision3d.TryEvaluateLimitVertices(step.Controls.AsSpan(), step.Faces.AsSpan(), out var limits,
                step.Creases.AsSpan(), step.CornerSharpness.AsSpan()))
            throw new InvalidOperationException("Expected a refinable fan.");
        var first = step.Controls.Length - cage.Faces.Length;
        for (var face = 0; face < cage.Faces.Length; face++)
        {
            var ring = source.Cell(face);
            await Assert.That(ring.IsPatch).IsFalse();
            await Assert.That(ring.Center().OffsetFrom(limits[first + face]).Length).IsLessThan(1e-11);
            var children = ring.Split(1e-9);
            foreach (var child in children)
            {
                await Assert.That(child.Error > ring.Error && child.Error < 1e-10).IsTrue();
                foreach (var grandchild in child.Split(1e-9))
                {
                    var p = grandchild.Center();
                    await Assert.That(Contained(ring.Controls, p) && Contained(child.Controls, p)).IsTrue();
                    var row = source.Weights(grandchild);
                    await Assert.That(row.Values.Sum()).IsEqualTo(1d).Within(1e-12);
                    await Assert.That(row.Values.All(w => w >= -1e-15)).IsTrue();
                    await Assert.That(source.OriginalCenter(grandchild).OffsetFrom(p).Length).IsLessThan(1e-11);
                }
            }
        }
    }

    [Test]
    public async Task Should_keep_a_semisharp_chart_in_rings_until_its_masks_decay()
    {
        var grid = Grid();
        var source = new FormLimitCage(grid, grid.Controls.ToArray(), 0, [new(new(6, 7), 1.5)], []);
        var cell = source.Cell(5);
        await Assert.That(cell.IsPatch).IsFalse();
        var first = cell.Split(1e-9);
        await Assert.That(first[0].IsPatch).IsFalse();
        await Assert.That(first[0].Split(1e-9).All(c => c.IsPatch)).IsTrue();
        await Assert.That(() => source.Cell(16)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => new FormLimitCage(grid, grid.Controls.ToArray(), 0, [new(new(6, 7), double.NaN)], []))
            .Throws<ArgumentException>();
        await Assert.That(() => new FormLimitCage(grid, grid.Controls.ToArray(), 0, [], [-1])).Throws<ArgumentException>();
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => source.Weights(first[0], cancelled.Token)).Throws<OperationCanceledException>();
    }

    private static bool Contained(Point3d[] hull, Point3d point)
    {
        for (var i = -1; i <= 1; i++)
        for (var j = -1; j <= 1; j++)
        for (var k = -1; k <= 1; k++)
        {
            var axis = new Vector3d(i, j, k);
            if (hull.All(p => point.OffsetFrom(p).Dot(axis) > 1e-9))
                return false;
        }
        return true;
    }

    private static FormControlCage3d Grid()
    {
        var points = Enumerable.Range(0, 25).Select(i => new Point3d(3 * (i % 5), i / 5, 0)).ToArray();
        var faces = new List<CageQuad>();
        for (var j = 0; j < 4; j++)
        for (var i = 0; i < 4; i++)
        {
            var k = 5 * j + i;
            faces.Add(new(k, k + 1, k + 6, k + 5));
        }
        return new(points, faces.ToArray());
    }

    private static FormControlCage3d Fan()
    {
        var points = new Point3d[11];
        points[0] = new(0, 0, 3);
        for (var k = 0; k < 10; k++)
        {
            var a = Math.Tau * k / 10;
            var radius = k % 2 == 0 ? 10 : 14;
            points[k + 1] = new(radius * Math.Cos(a), radius * Math.Sin(a), .5 * (k % 3));
        }
        var faces = new CageQuad[5];
        for (var k = 0; k < faces.Length; k++)
            faces[k] = new(0, 1 + 2 * k, 2 + 2 * k, 1 + (2 * k + 2) % 10);
        return new(points, faces);
    }
}
