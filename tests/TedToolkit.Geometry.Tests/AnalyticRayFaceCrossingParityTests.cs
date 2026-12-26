// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// SolidCore query/brep.rs::slanted_rays_cross_a_box_where_the_slabs_say
// and slanted_rays_cross_a_cylinders_side_where_the_circle_says.

namespace TedToolkit.Geometry.Tests;

internal sealed class AnalyticRayFaceCrossingParityTests
{
    [Test]
    public async Task Should_match_the_slab_entry_and_exit_of_slanted_rays_across_a_cube(CancellationToken cancellationToken)
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-5, -5, -5)), 10, 10, 10);
        var rays = cube.PrepareRayQueries();
        var crossed = 0;
        for (var i = -8; i <= 8; i++)
        for (var j = -8; j <= 8; j++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var a = i * .9;
            var c = j * .7;
            await Check(new(-30, a, c), new(1, .2, .1));
            await Check(new(a, -30, c), new(-.3, 1, .25));
            await Check(new(a, c, 30), new(.15, -.2, -1));
        }
        await Assert.That(crossed).IsGreaterThan(200);

        async Task Check(Point3d origin, Vector3d direction)
        {
            direction.TryNormalizeDirection(out var unit);
            var hits = rays.FindFaceHits(origin, unit);
            var first = double.NegativeInfinity;
            var last = double.PositiveInfinity;
            if (!Clip(origin.X, unit.X) || !Clip(origin.Y, unit.Y) || !Clip(origin.Z, unit.Z) || first > last + 1e-9)
            {
                await Assert.That(hits.Length).IsEqualTo(0);
                return;
            }
            if (last - first <= 1e-6)
                return;
            await Assert.That(hits.Length).IsGreaterThanOrEqualTo(2);
            await Assert.That(Math.Abs(hits[0].Distance - first)).IsLessThan(1e-9);
            await Assert.That(Math.Abs(hits[^1].Distance - last)).IsLessThan(1e-9);
            crossed++;

            bool Clip(double coordinate, double delta)
            {
                if (Math.Abs(delta) < 1e-12)
                    return Math.Abs(coordinate) <= 5;
                var lo = (-5 - coordinate) / delta;
                var hi = (5 - coordinate) / delta;
                first = Math.Max(first, Math.Min(lo, hi));
                last = Math.Min(last, Math.Max(lo, hi));
                return true;
            }
        }
    }

    [Test]
    public async Task Should_match_the_circle_roots_of_slanted_rays_through_the_wall(CancellationToken cancellationToken)
    {
        var cylinder = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20);
        var rays = cylinder.PrepareRayQueries();
        var crossed = 0;
        for (var i = -70; i <= 70; i++)
        {
            cancellationToken.ThrowIfCancellationRequested();
            var y = i * .1;
            await Check(new(-30, y, 10), new(1, .1, .05));
            await Check(new(y, -30, 4), new(-.2, 1, .1));
        }
        await Assert.That(crossed).IsGreaterThan(150);

        async Task Check(Point3d origin, Vector3d direction)
        {
            direction.TryNormalizeDirection(out var unit);
            var hits = rays.FindFaceHits(origin, unit);
            var a = unit.X * unit.X + unit.Y * unit.Y;
            var b = 2 * (origin.X * unit.X + origin.Y * unit.Y);
            var c = origin.X * origin.X + origin.Y * origin.Y - 25;
            var discriminant = b * b - 4 * a * c;
            var nearest = Math.Sqrt(Math.Max(0, c + 25 - b * b / (4 * a)));
            if (Math.Abs(nearest - 5) < .001)
                return;
            if (discriminant < 0)
            {
                await Assert.That(hits.Length).IsEqualTo(0);
                return;
            }
            var first = (-b - Math.Sqrt(discriminant)) / (2 * a);
            var last = (-b + Math.Sqrt(discriminant)) / (2 * a);
            await Assert.That(origin.Z + first * unit.Z is >= 0 and <= 20).IsTrue();
            await Assert.That(origin.Z + last * unit.Z is >= 0 and <= 20).IsTrue();
            await Assert.That(hits.Length).IsEqualTo(2);
            await Assert.That(Math.Abs(hits[0].Distance - first)).IsLessThan(1e-9);
            await Assert.That(Math.Abs(hits[1].Distance - last)).IsLessThan(1e-9);
            crossed++;
        }
    }

    [Test]
    public async Task Should_keep_axial_cap_contacts_and_reject_a_ray_outside_the_disk()
    {
        var solid = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20);
        var caps = solid.FindFaceHits(new(1, 1, -10), new(0, 0, 1));
        await Assert.That(caps.Length).IsEqualTo(2);
        await Assert.That(caps[0].Distance).IsEqualTo(10d).Within(1e-9);
        await Assert.That(caps[1].Distance).IsEqualTo(30d).Within(1e-9);
        var outside = solid.FindFaceHits(new(4, 4, -10), new(0, 0, 1));
        await Assert.That(outside.Length).IsEqualTo(0);
    }

    [Test]
    public async Task Should_solve_the_actual_surface_when_the_cylinder_label_has_the_wrong_radius()
    {
        var solid = BrepPrimitives.CreateCylinder(Frame3d.Identity, 5, 20);
        var faces = solid.Faces.ToArray();
        var wall = Array.FindIndex(faces, face => face.SurfaceLabel is CylinderFaceLabel);
        faces[wall] = faces[wall].WithSurfaceLabel(new CylinderFaceLabel(Frame3d.Identity, 2));
        var body = new Brep(solid.Vertices.ToArray(), solid.Edges.ToArray(), solid.Loops.ToArray(), faces,
            solid.Shells.ToArray(), solid.Regions.ToArray(), solid.Tolerance);
        var hits = body.FindFaceHits(new(-30, 3, 10), new(1, 0, 0));
        await Assert.That(hits.Length).IsEqualTo(2);
        await Assert.That(hits[0].Distance).IsEqualTo(26d).Within(1e-9);
        await Assert.That(hits[1].Distance).IsEqualTo(34d).Within(1e-9);
    }
}
