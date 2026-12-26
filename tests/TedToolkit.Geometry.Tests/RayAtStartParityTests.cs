// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts topology/shell.rs::shell_ray_at_start_reports_distance_and_tolerance and
// topology/brep/p6.rs::nest_ray_keeps_start_point_and_retries_opposite_only_on_start_hit.

namespace TedToolkit.Geometry.Tests;

internal sealed class RayAtStartParityTests
{
    private static readonly Vector3d X = new(1, 0, 0);

    [Test]
    [Arguments(0d)]
    [Arguments(-200000d)]
    public async Task Should_report_the_same_start_hit_on_the_body_and_its_inner_shell(double shift)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(0, shift, 0)), 10, 10, 10);
        var shell = box.GetRegion(new(1)).Shells[0];
        var point = new Point3d(0, shift + 5, 5);
        var threshold = 1e-12 * (1 + Math.Max(Math.Abs(shift + 5), 5));
        var body = box.RayFire(point, X, box.Tolerance);
        var boundary = box.RayFireAtShell(shell, point, X, box.Tolerance);
        foreach (var attempt in new[] { body, boundary })
        {
            await Assert.That(attempt.StartsOnBoundary).IsTrue();
            await Assert.That(attempt.Hit).IsNull();
            await Assert.That(attempt.Region).IsNull();
            await Assert.That(attempt.HitAtStart).IsNotNull();
            var hit = attempt.HitAtStart!.Value;
            await Assert.That(Math.Abs(hit.Distance)).IsLessThan(1e-12);
            await Assert.That(hit.Tolerance).IsEqualTo(threshold);
        }
        if (shift == 0)
            await Assert.That(boundary.HitAtStart!.Value.Tolerance).IsEqualTo(6 * 1e-12);
    }

    [Test]
    [Arguments(3e-12, true)]
    [Arguments(6e-12, false)]
    [Arguments(8e-12, false)]
    public async Task Should_distinguish_a_tiny_positive_hit_from_the_strict_start_limit(double gap, bool refused)
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var shell = box.GetRegion(new(1)).Shells[0];
        var point = new Point3d(-gap, 5, 5);
        foreach (var attempt in new[] { box.RayFire(point, X), box.RayFireAtShell(shell, point, X) })
        {
            await Assert.That(attempt.StartsOnBoundary).IsEqualTo(refused);
            if (refused)
            {
                await Assert.That(attempt.HitAtStart!.Value.Distance).IsEqualTo(gap).Within(1e-15);
                await Assert.That(attempt.HitAtStart.Value.Tolerance).IsEqualTo(6e-12);
            }
            else
            {
                await Assert.That(attempt.HitAtStart).IsNull();
                await Assert.That(attempt.Hit!.Value.Distance).IsEqualTo(gap).Within(1e-15);
                await Assert.That(attempt.Region!.Value).IsEqualTo(new BrepRegionId(0));
            }
        }
    }

    [Test]
    public async Task Should_check_the_distance_of_the_selected_vertex_after_the_body_tie_break()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var shell = new BrepShellId(box.Shells.Length);
        var vertex = new BrepVertexId(box.Vertices.Length);
        var owner = new BrepRegionId(1);
        var regions = box.Regions.ToArray();
        regions[1] = new(false, [.. regions[1].Shells, shell]);
        var body = new Brep([.. box.Vertices, new(new(5e-5, 5, 5))], box.Edges.ToArray(), box.Loops.ToArray(),
            box.Faces.ToArray(), [.. box.Shells, new(owner, [], [], vertex)], regions);
        var origin = new Point3d(0, 5, 5);
        // The vertex in the tie band wins over the exact zero-distance face.
        // The hit chosen by p2.rs is 5e-5 along the ray, above the start threshold.
        var result = body.RayFire(origin, X);
        await Assert.That(result.StartsOnBoundary).IsFalse();
        await Assert.That(result.HitAtStart).IsNull();
        await Assert.That(result.Hit!.Value.Vertex!.Value).IsEqualTo(vertex);
        await Assert.That(result.Hit.Value.Distance).IsEqualTo(5e-5);
        var onShell = body.RayFireAtShell(box.GetRegion(owner).Shells[0], origin, X);
        await Assert.That(onShell.StartsOnBoundary).IsTrue();
        await Assert.That(onShell.HitAtStart!.Value.Tolerance).IsEqualTo(6e-12);
    }

    [Test]
    public async Task Should_fire_only_at_distinct_boundary_faces_and_leave_a_shell_miss_unclassified()
    {
        var box = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 10, 10);
        var target = box.GetRegion(new(1)).Shells[0];
        var hit = box.RayFireAtShell(target, new(5, 5, 5), X.Scale(17));
        await Assert.That(hit.Hit!.Value.Kind).IsEqualTo(BrepRayHitKind.Face);
        await Assert.That(hit.Hit.Value.Distance).IsEqualTo(5d).Within(1e-12);
        await Assert.That(hit.Region!.Value).IsEqualTo(new BrepRegionId(1));
        await Assert.That(hit.HitAtStart).IsNull();
        var exterior = new Point3d(15, 5, 5);
        var miss = box.RayFireAtShell(target, exterior, X);
        await Assert.That(miss).IsEqualTo(default(BrepRayResult));
        await Assert.That(box.RayFire(exterior, X).Region!.Value).IsEqualTo(new BrepRegionId(0));

        var sheet = BrepPrimitives.CreatePlanarRectangle(Frame3d.Identity, 10, 10);
        var sheetMiss = sheet.RayFireAtShell(new(0), new(5, 5, 0), new(0, 0, 1));
        await Assert.That(sheetMiss).IsEqualTo(default(BrepRayResult));
        await Assert.That(() => box.RayFireAtShell(new(-1), default, X)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => box.RayFireAtShell(target, new(double.NaN, 5, 5), X)).Throws<ArgumentException>();
        await Assert.That(() => box.RayFireAtShell(target, default, default)).Throws<ArgumentException>();
        await Assert.That(() => box.RayFireAtShell(target, default, X, -1)).Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_reverse_a_nesting_ray_once_at_the_same_origin_only_after_a_start_hit()
    {
        var origin = new Point3d(100000, -200000, 50000);
        var direction = new Vector3d(1, 1, 1);
        var calls = new List<(Point3d, Vector3d)>();
        Brep.NestingRayAttempt start = new(null, new(0, 1e-6));
        Brep.NestingRayAttempt second = new(null, new(-1e-6, 1e-6));
        Brep.NestingRayAttempt normal = new(true);
        var first = normal;
        var retry = second;
        await Assert.That(Brep.FireNestingRay(origin, direction, Fire)).IsEqualTo(normal);
        await Assert.That(calls.Count).IsEqualTo(1);
        calls.Clear();
        first = new(null);
        await Assert.That(Brep.FireNestingRay(origin, direction, Fire)).IsEqualTo(first);
        await Assert.That(calls.Count).IsEqualTo(1);
        calls.Clear();
        first = start;
        retry = normal;
        await Assert.That(Brep.FireNestingRay(origin, direction, Fire)).IsEqualTo(normal);
        await Assert.That(calls.Count).IsEqualTo(2);
        await Assert.That(calls[0]).IsEqualTo((origin, direction));
        await Assert.That(calls[1]).IsEqualTo((origin, direction.Scale(-1)));
        calls.Clear();
        retry = second;
        await Assert.That(Brep.FireNestingRay(origin, direction, Fire)).IsEqualTo(second);
        await Assert.That(calls.Count).IsEqualTo(2);
        await Assert.That(calls[0]).IsEqualTo((origin, direction));
        await Assert.That(calls[1]).IsEqualTo((origin, direction.Scale(-1)));

        Brep.NestingRayAttempt Fire(Point3d point, Vector3d ray)
        {
            calls.Add((point, ray));
            return calls.Count == 1 ? first : retry;
        }
    }
}
