// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Ports SolidCore's eval/sweep_along.rs tests.

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceSweepDirectionTests
{
    private static readonly Vector3d Sweep = new(0, 0, 2.5);
    private static readonly Coordinate3 X = new(1, 0, 0);
    private static readonly Coordinate3 Y = new(0, 1, 0);
    private static readonly Coordinate3 Z = new(0, 0, 1);

    [Test]
    public async Task Should_recognize_planes_that_hold_the_direction_and_cylinders_that_wrap_it()
    {
        await Assert.That(SurfaceOperations.RunsAlong(new PlaneSurfaceRecord(new(1, 2, 3), X, Z), Sweep) is true).IsTrue();
        await Assert.That(SurfaceOperations.RunsAlong(new PlaneSurfaceRecord(new(1, 2, 3), X, Y), Sweep) is false).IsTrue();
        await Assert.That(SurfaceOperations.RunsAlong(new PlaneSurfaceRecord(new(1, 2, 3), new(1, 0, 1), Y), Sweep) is false)
            .IsTrue();
        await Assert.That(SurfaceOperations.RunsAlong(new PlaneThroughPointsRecord(default, new(0, 3, 0), new(0, 0, 4)), Sweep) is true)
            .IsTrue();
        await Assert.That(SurfaceOperations.RunsAlong(new CylinderSurfaceRecord(new(default, X, Y), 2), Sweep) is true).IsTrue();
        await Assert.That(SurfaceOperations.RunsAlong(new CylinderSurfaceRecord(new(default, X, Z), 2), Sweep) is false).IsTrue();
        await Assert.That(new SphereSurface3d(default, 1).RunsAlong(Sweep) is false).IsTrue();
    }

    [Test]
    public async Task Should_handle_small_angular_departures_invalid_directions_and_degenerate_planes()
    {
        var wall = new PlanarSurface3d(default, new(1, 0, 0), new(0, 0, 1));
        await Assert.That(wall.RunsAlong(new(0, 1e-7, 1)) is true).IsTrue();
        await Assert.That(wall.RunsAlong(new(0, 1e-5, 1)) is false).IsTrue();
        await Assert.That(wall.RunsAlong(new(0, 0, 1e-200)) is true).IsTrue();
        await Assert.That(new CylinderSurface3d(default, 1).RunsAlong(new(1e-7, 0, -1)) is true).IsTrue();
        await Assert.That(new CylinderSurface3d(default, 1).RunsAlong(new(1e-5, 0, 1)) is false).IsTrue();
        await Assert.That(wall.RunsAlong(default)).IsNull();
        await Assert.That(wall.RunsAlong(new(double.NaN, 0, 1))).IsNull();
        await Assert.That(SurfaceOperations.RunsAlong(new PlaneSurfaceRecord(default, X, new(2, 0, 0)), Sweep) is false).IsTrue();
    }
}
