// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Public replays of doc/src/tspline_surface.rs and engine/src/cmd/surface_tspline_tests.rs.

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplinePickParityTests
{
    [Test]
    public async Task Should_skip_the_frame_and_lift_the_middle_control_by_nine_to_raise_the_sheet_by_four()
    {
        var cage = TSplineSurface3d.CreateFlat(120, 120, 4, 4);
        await Assert.That(cage.GetNearestControlPointIndex(new(-30, -30, 0)) ?? -1).IsEqualTo(8);
        await Assert.That(cage.GetNearestControlPointIndex(cage.ControlPoints[0]) ?? -1).IsEqualTo(8);
        await Assert.That(cage.GetNearestControlPointIndex(new(45, 45, 0)) ?? -1).IsEqualTo(16);
        Point3d[] picks = [new(60, 60, 0)];
        await Assert.That(cage.GetNearestControlPointIndex(picks[0]) ?? -1).IsEqualTo(24);
        var lifted = cage.MovePickedControlPoints(picks, new(0, 0, 9));
        var placed = cage.MovePickedControlPointsTo(picks, [new(60, 60, 9)]);
        await Assert.That(lifted.ControlPoints.Length).IsEqualTo(49);
        await Assert.That(lifted.ControlPoints[24].Z).IsEqualTo(9d);
        await Assert.That(lifted.Evaluate(2, 2).Z).IsEqualTo(4d).Within(1e-12);
        await Assert.That(placed.ControlPoints.SequenceEqual(lifted.ControlPoints)).IsTrue();
        await Assert.That(cage.ControlPoints[24].Z).IsEqualTo(0d);

        var corner = cage.MovePickedControlPoints([new(-30, -30, 0)], new(0, 0, 6));
        await Assert.That(corner.Evaluate(0, 0).Z).IsEqualTo(6d).Within(1e-12);
    }

    [Test]
    public async Task Should_resolve_the_inserted_control_then_recompute_indices_after_removing_its_cell_cross()
    {
        var flat = TSplineSurface3d.CreateFlat(120, 120, 4, 4);
        var split = flat.SplitCells([new(1.5, 1.5)]);
        var centre = new Point3d(45, 45, 0);
        await Assert.That(split.GetNearestControlPointIndex(centre) ?? -1).IsEqualTo(23);
        await Assert.That(split.GetNearestControlPointIndex(new(60, 60, 0)) ?? -1).IsEqualTo(29);
        var raised = split.MovePickedControlPointsTo([new(45, 45, .1)], [new(45, 45, 10)]);
        await Assert.That(raised.ControlPoints[23].Z).IsEqualTo(10d);
        await Assert.That(raised.Evaluate(1.5, 1.5).Z).IsEqualTo(3240d / 577).Within(1e-12);
        var back = raised.MergeCells([new(1.25, 1.25), new(1.75, 1.25), new(1.25, 1.75), new(1.75, 1.75)]);
        await Assert.That(back.GetNearestControlPointIndex(centre) ?? -1).IsEqualTo(16);
        await Assert.That(back.GetNearestControlPointIndex(new(60, 60, 0)) ?? -1).IsEqualTo(24);
        await Assert.That(back.ControlPoints.SequenceEqual(flat.ControlPoints)).IsTrue();
    }

    [Test]
    public async Task Should_move_distinct_vertices_in_one_snapshot_and_subtract_from_the_actual_control_positions()
    {
        var cage = TSplineSurface3d.CreateFlat(2, 1, 2, 1, 1);
        Point3d[] picks = [new(.1, 0, 0), new(.9, 0, 0)];
        var swapped = cage.MovePickedControlPointsTo(picks, [new(1, 0, 0), new(0, 0, 0)]);
        await Assert.That(swapped.ControlPoints[0]).IsEqualTo(new Point3d(1, 0, 0));
        await Assert.That(swapped.ControlPoints[1]).IsEqualTo(default(Point3d));
        await Assert.That(swapped.GetNearestControlPointIndex(default) ?? -1).IsEqualTo(1);

        var twice = cage.MoveControlPoints([new(0, new(0, 0, 1)), new(0, new(0, 0, 2))]);
        await Assert.That(twice.ControlPoints[0].Z).IsEqualTo(3d);
        await Assert.That(() => cage.MovePickedControlPoints([default, new(.1, 0, 0)], new(0, 0, 1))).Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPointsTo([default, new(.1, 0, 0)], picks)).Throws<ArgumentException>();
        await Assert.That(cage.ControlPoints[0]).IsEqualTo(default(Point3d));
    }

    [Test]
    public async Task Should_keep_the_first_equal_rounded_distance_and_ignore_unrepresentable_distances()
    {
        // A squared length of 1 + 2^-52 has a square root that rounds to
        // exactly one, tying the second control in vec_geom::nearest_point.
        var width = Math.ScaleB(1, -26);
        var cage = TSplineSurface3d.CreateFlat(width, 2, 1, 1, 1);
        await Assert.That(cage.GetNearestControlPointIndex(new(width, 0, 1)) ?? -1).IsEqualTo(0);
        await Assert.That(cage.GetNearestControlPointIndex(new(width, 0, 0)) ?? -1).IsEqualTo(1);
        await Assert.That(cage.GetNearestControlPointIndex(new(double.NaN, 0, 0))).IsNull();
        await Assert.That(cage.GetNearestControlPointIndex(new(1e300, 0, 0))).IsNull();
        await Assert.That(() => cage.MovePickedControlPoints([new(1e300, 0, 0)], default)).Throws<ArgumentException>();
    }

    [Test]
    public async Task Should_refuse_invalid_batches_before_publishing_any_displacement()
    {
        var cage = TSplineSurface3d.CreateFlat(120, 120, 4, 4);
        await Assert.That(() => cage.MovePickedControlPoints([], default)).Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPoints(new Point3d[16385], default)).Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPointsTo([default], [default, default])).Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPointsTo([default], [new(0, 0, double.NaN)])).Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPoints([default], new(0, double.PositiveInfinity, 0))).Throws<ArgumentException>();
        await Assert.That(() => cage.MovePickedControlPoints([default], new(0, 0, 1e300))).Throws<NotSupportedException>();
        await Assert.That(cage.Evaluate(0, 0).Z).IsEqualTo(0d);
    }
}
