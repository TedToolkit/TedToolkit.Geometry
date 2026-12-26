// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports the three drawing witnesses in cad-geom/src/torus_view.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class DrawingRadiusDimensionParityTests
{
    private static readonly Point3d Centre = new(300, 20, 7.5);
    private static readonly Vector3d Axis = new(0, 0, 1);
    private static readonly Vector3d Front = new(0, -1, 0);

    [Test]
    public async Task Should_show_both_tube_circles_only_square_to_the_ring_axis()
    {
        await Assert.That(DrawingRadiusDimension.TryGetTubeCentres(Centre, Axis, 17.5, Front, 1e-6,
            out var circles, out var refusal)).IsTrue();
        await Assert.That(refusal).IsEqualTo(DrawingTubeCircleRefusal.None);
        await Assert.That(circles.First).IsEqualTo(new Point3d(282.5, 20, 7.5));
        await Assert.That(circles.Second).IsEqualTo(new Point3d(317.5, 20, 7.5));
        await CheckRefusal(Axis, Axis, 1e-6, DrawingTubeCircleRefusal.Leans);
        await CheckRefusal(Axis, new(0, -1, .1), 1e-6, DrawingTubeCircleRefusal.Leans);
        await CheckRefusal(default, Front, 1e-6, DrawingTubeCircleRefusal.NoDirection);
    }

    [Test]
    public async Task Should_measure_the_angle_from_the_views_horizontal_toward_its_vertical()
    {
        var centre = new Point3d(317.5, 20, 7.5);
        Point3d At(double angle) => DrawingRadiusDimension.CirclePoint(centre, new(1, 0, 0), Axis, 2.5, angle);
        await Assert.That(At(0)).IsEqualTo(new Point3d(320, 20, 7.5));
        await Assert.That(At(Math.PI / 2).TryGetDistance(new(317.5, 20, 10), out var gap)).IsTrue();
        await Assert.That(gap.Value).IsLessThan(1e-12);
    }

    [Test]
    public async Task Should_recognise_the_same_torus_turned_over_but_distinguish_its_radii_and_axis()
    {
        var torus = new ToroidalSurface3d(Frame3d.Identity, 17.5, 2.5);
        await Assert.That(Frame3d.TryCreate(default, new(1, 0, 0), Front, out var flipped)).IsTrue();
        await Assert.That(Frame3d.TryCreate(default, new(0, 1, 0), Axis, out var sideways)).IsTrue();
        await Assert.That(DrawingRadiusDimension.SameTorus(torus, new(flipped, 17.5, 2.5), 1e-6, .999999)).IsTrue();
        await Assert.That(DrawingRadiusDimension.SameTorus(torus, new(default, 17.5, 3), 1e-6, .999999)).IsFalse();
        await Assert.That(DrawingRadiusDimension.SameTorus(torus, new(sideways, 17.5, 2.5), 1e-6, .999999)).IsFalse();
    }

    [Test]
    public async Task Should_keep_the_direction_floor_and_allow_lean_equality_but_require_a_side()
    {
        await CheckRefusal(Axis, new(0, -1e-9, 0), 1e-6, DrawingTubeCircleRefusal.NoDirection);
        await CheckRefusal(new(double.MaxValue, 0, 0), Front, 1e-6, DrawingTubeCircleRefusal.NoDirection);
        await CheckRefusal(Axis, new(0, double.NaN, 1), 1e-6, DrawingTubeCircleRefusal.NoDirection);
        await CheckRefusal(Axis, Axis, 1, DrawingTubeCircleRefusal.Leans);
        var oblique = new Vector3d(0, -4, 3);
        await Assert.That(DrawingRadiusDimension.TryGetTubeCentres(Centre, new(0, 0, 7), 17.5, oblique, .6,
            out var circles, out _)).IsTrue();
        await Assert.That(circles.First).IsEqualTo(new Point3d(282.5, 20, 7.5));
        await CheckRefusal(Axis, oblique, Math.BitDecrement(.6), DrawingTubeCircleRefusal.Leans);
        await Assert.That(DrawingRadiusDimension.TryGetTubeCentres(Centre, Axis, 17.5, new(0, 1, 0), 0,
            out var reversed, out _)).IsTrue();
        await Assert.That(reversed.First).IsEqualTo(circles.Second);
    }

    [Test]
    public async Task Should_require_strict_distance_radius_and_direction_thresholds()
    {
        var torus = new ToroidalSurface3d(default, 4, 1);
        var moved = Frame3d.Identity.Translate(new(.5, 0, 0));
        await Assert.That(DrawingRadiusDimension.SameTorus(torus, new(moved, 4, 1), .5, .99)).IsFalse();
        await Assert.That(DrawingRadiusDimension.SameTorus(torus, new(default, 4.5, 1), .5, .99)).IsFalse();
        await Assert.That(DrawingRadiusDimension.SameTorus(torus, new(default, 4, 1.5), .5, .99)).IsFalse();
        await Assert.That(DrawingRadiusDimension.SameTorus(torus, torus, .5, 1)).IsFalse();
        await Assert.That(DrawingRadiusDimension.SameTorus(torus, new(moved, 4.5, 1.5), Math.BitIncrement(.5), .99))
            .IsTrue();
    }

    private static async Task CheckRefusal(Vector3d axis, Vector3d normal, double lean, DrawingTubeCircleRefusal expected)
    {
        await Assert.That(DrawingRadiusDimension.TryGetTubeCentres(Centre, axis, 17.5, normal, lean,
            out var circles, out var refusal)).IsFalse();
        await Assert.That(refusal).IsEqualTo(expected);
        await Assert.That(circles.First).IsEqualTo(default(Point3d));
        await Assert.That(circles.Second).IsEqualTo(default(Point3d));
    }
}
