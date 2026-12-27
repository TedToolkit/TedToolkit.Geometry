// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/surface_tspline_tests.rs::{grid,the_net_lists_points_lines_and_squares_in_the_world}.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineWorldNetParityTests
{
    [Test]
    public async Task Should_keep_frame_ids_and_cell_parameters_in_the_world_snapshot()
    {
        var sheet = TSplineSurface3d.CreateFlatOnPlane(default, 120, 120, out var frame, centred: false);
        var net = sheet.GetPlacedControlNet(frame);
        await Assert.That(net.Points.Length).IsEqualTo(49);
        await Assert.That(net.Frame.Length).IsEqualTo(24);
        await Assert.That(net.Lines.Length).IsEqualTo(40);
        await Assert.That(net.Cells.Length).IsEqualTo(16);
        var square = net.Cells.Single(c => c.At == new Point2d(1.5, 2.5));
        await Assert.That(square.Outline.Length).IsEqualTo(4);
        await Assert.That(square.Point.OffsetFrom(new(45, 75, 0)).Length).IsLessThan(1e-9);
        await Assert.That(net.Frame.Contains(0)).IsTrue();
        await Assert.That(net.Frame.Contains(24)).IsFalse();
        await Assert.That(net.Lines.SequenceEqual(sheet.GetCageLines())).IsTrue();

        var local = TSplineSurface3d.CreateFlatOnPlane(default, 120, 120, out var centred);
        var occurrence = new Transform3d(new(80, 5, 10), new(0, 1, 0), new(0, 0, 1));
        var moved = local.MoveControlPoints([new(24, new(0, 0, 9))]);
        var world = moved.GetPlacedControlNet(centred, occurrence);
        await Assert.That(world.Points[24]).IsEqualTo(new Point3d(89, 5, 10));
        // The hidden corner averages (-1, -1, 0) on each repeated knot ray.
        // Its Cartesian coordinates are (-20, -20), one Greville step outside the cage.
        await Assert.That(world.Points[0]).IsEqualTo(new Point3d(80, -75, -70));
        await Assert.That(world.Cells.Single(c => c.At == square.At).Point
            .OffsetFrom(new(80 + 9 * 529d / 2304, -10, 25)).Length).IsLessThan(1e-9);
        await Assert.That(local.ControlPoints[24]).IsEqualTo(new Point3d(60, 60, 0));
    }

    [Test]
    public async Task Should_centre_the_visible_rectangle_and_refuse_out_of_budget_corners()
    {
        var local = TSplineSurface3d.CreateFlatOnPlane(default, 100, 60, out var frame, spansV: 3);
        var sheet = BrepPrimitives.CreatePlacedTSplineSheet(local, frame);
        await Assert.That(sheet.Faces[0].Surface.Evaluate(0, 0).OffsetFrom(new(-50, -30, 0)).Length).IsLessThan(1e-9);
        await Assert.That(sheet.Faces[0].Surface.Evaluate(4, 3).OffsetFrom(new(50, 30, 0)).Length).IsLessThan(1e-9);
        if (!Frame3d.TryCreate(new(1000, 0, 0), new(.6, .8, 0), new(-.8, .6, 0), out var plane))
            throw new InvalidOperationException("The rotated plane should be rigid.");
        _ = TSplineSurface3d.CreateFlatOnPlane(plane, 2, 2, out var oblique);
        await Assert.That(oblique.Origin.X).IsEqualTo((1000d - plane.XAxis.X) - plane.YAxis.X);

        var outside = new Frame3d().Translate(new(-99_951, 0, 0));
        await Assert.That(() => TSplineSurface3d.CreateFlatOnPlane(outside, 100, 60, out _)).Throws<ArgumentException>();
        await Assert.That(() => TSplineSurface3d.CreateFlatOnPlane(default, 1, 1, out _, degree: 5)).Throws<ArgumentOutOfRangeException>();
    }
}
