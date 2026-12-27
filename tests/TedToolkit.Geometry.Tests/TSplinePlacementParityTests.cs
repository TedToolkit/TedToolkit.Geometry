// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays engine/src/cmd/surface_tspline_tests.rs and doc/src/tspline_surface.rs::placed_spline.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplinePlacementParityTests
{
    [Test]
    public async Task Should_replay_the_centred_rectangle_from_the_local_corner_without_mutating_the_definition()
    {
        // a_new_grid_is_its_flat_rectangle, centred by the caller's choice of corner.
        var local = TSplineSurface3d.CreateFlat(100, 60, 4, 3);
        var frame = Translation(new(-50, -30, 0));
        var body = BrepPrimitives.CreatePlacedTSplineSheet(local, frame);
        await Assert.That(body.Faces.Length).IsEqualTo(1);
        await Assert.That(body.GetSurfaceArea()).IsEqualTo(6000d).Within(1e-6);
        var patch = body.Faces[0].Surface;
        await Assert.That(patch.Evaluate(0, 0).OffsetFrom(new(-50, -30, 0)).Length).IsLessThan(1e-9);
        await Assert.That(patch.Evaluate(4, 3).OffsetFrom(new(50, 30, 0)).Length).IsLessThan(1e-9);
        await Assert.That(patch.Evaluate(2, 1.5).OffsetFrom(default).Length).IsLessThan(1e-9);
        await Assert.That(local.Evaluate(2, 1.5).OffsetFrom(new(50, 30, 0)).Length).IsLessThan(1e-9);

        // The portable surface stores local controls. The caller retains the
        // placement separately and supplies it on each feature replay.
        var saved = JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(local));
        var matrix = new double[16];
        frame.CopyRowVectorMatrixTo(matrix);
        var placedFrame = JsonSerializer.Serialize(matrix);
        var record = JsonSerializer.Deserialize<SurfaceRecord>(saved) as TSplineSurfaceRecord
            ?? throw new InvalidOperationException("Expected a local T-spline.");
        var restored = (TSplineSurface3d)SurfaceConverter.ToKernel(record);
        var values = JsonSerializer.Deserialize<double[]>(placedFrame)
            ?? throw new InvalidOperationException("Expected a caller-owned placement.");
        var replay = BrepPrimitives.CreatePlacedTSplineSheet(restored, Transform3d.FromRowVectorMatrix(values));
        await Assert.That(restored.ControlPoints.SequenceEqual(local.ControlPoints)).IsTrue();
        await Assert.That(replay.Faces[0].Surface.ControlPoints.SequenceEqual(patch.ControlPoints)).IsTrue();
    }

    [Test]
    public async Task Should_apply_the_picked_plane_once_and_keep_the_vertices_and_cell_values_in_the_same_space()
    {
        // a_picked_plane_places_the_sheet_once_in_a_moved_occurrence. The
        // world plane already accounts for the occurrence's +80 X translation.
        var local = TSplineSurface3d.CreateFlat(20, 20, 2, 2);
        var placement = Translation(new(75, -5, 10));
        var placed = local.PlaceCage(placement);
        await Assert.That(placed.ControlPoints[12]).IsEqualTo(new Point3d(85, 5, 10));
        await Assert.That(placed.GetNearestControlPointIndex(new(85, 5, 10)) ?? -1).IsEqualTo(12);
        await Assert.That(placed.GetFrameVertices().SequenceEqual(local.GetFrameVertices())).IsTrue();
        await Assert.That(placed.ControlPoints[0]).IsEqualTo(placement.Transform(local.ControlPoints[0]));
        await Assert.That(placed.GetCells().Length).IsEqualTo(4);
        foreach (var cell in placed.GetCells())
            await Assert.That(cell.Point.OffsetFrom(new(75 + 10 * cell.At.X, -5 + 10 * cell.At.Y, 10)).Length).IsLessThan(1e-10);
        var sheet = BrepPrimitives.CreatePlacedTSplineSheet(local, placement);
        await Assert.That(sheet.Faces[0].Surface.Evaluate(1, 1).OffsetFrom(new(85, 5, 10)).Length).IsLessThan(1e-9);
    }

    [Test]
    public async Task Should_rotate_the_local_lift_before_completing_a_split_grid_and_replay_a_merge()
    {
        // moving_the_middle_point_lifts_the_sheet_by_its_blending_value,
        // a_split_and_a_merge_keep_a_flat_sheet_one_face, and the net at (1.5,2.5).
        var flat = TSplineSurface3d.CreateFlat(120, 120, 4, 4);
        var turn = new Transform3d(new(20, 5, 7), new(0, 1, 0), new(0, 0, 1));
        var placed = flat.PlaceCage(turn);
        var cell = placed.GetCells().Single(c => c.At == new Point2d(1.5, 2.5));
        await Assert.That(cell.Point.OffsetFrom(new(20, 50, 82)).Length).IsLessThan(1e-9);

        // A +9 move along local Z becomes a +4 limit lift along model X.
        var lifted = flat.MoveControlPoints([new(24, new(0, 0, 9))]);
        var body = BrepPrimitives.CreatePlacedTSplineSheet(lifted, turn);
        await Assert.That(body.Faces[0].Surface.Evaluate(2, 2).OffsetFrom(new(24, 65, 67)).Length).IsLessThan(1e-10);

        var split = flat.SplitCells([new(1.5, 1.5)]);
        var net = split.PlaceCage(turn);
        await Assert.That(net.ControlPoints.Length).IsEqualTo(54);
        await Assert.That(net.IsRegular).IsFalse();
        await Assert.That(net.Runs.SequenceEqual(split.Runs)).IsTrue();
        var cross = BrepPrimitives.CreatePlacedTSplineSheet(split, turn, tolerance: 1e-6);
        await Assert.That(cross.Faces.Length).IsEqualTo(1);
        await Assert.That(cross.Tolerance).IsEqualTo(1e-6);
        await Assert.That(cross.GetSurfaceArea()).IsEqualTo(14_400d).Within(144);
        foreach (var station in net.GetCells())
            await Assert.That(cross.Faces[0].Surface.Evaluate(station.At.X, station.At.Y)
                .OffsetFrom(station.Point).Length).IsLessThan(1e-9);
        var merged = split.MergeCells([new(1.25, 1.25), new(1.75, 1.25), new(1.25, 1.75), new(1.75, 1.75)]);
        await Assert.That(merged.PlaceCage(turn).ControlPoints.SequenceEqual(placed.ControlPoints)).IsTrue();
        await Assert.That(BrepPrimitives.CreatePlacedTSplineSheet(merged, turn).GetSurfaceArea()).IsEqualTo(14_400d).Within(1e-6);
    }

    [Test]
    public async Task Should_place_the_checked_cartesian_net_before_reweighting_including_accepted_axis_rounding()
    {
        var unit = TSplineSurface3d.CreateFlat(1, 1, 1, 1, 1);
        HomogeneousPoint3d[] net = [new(default, 1), new(new(1, 0, 0), 49),
            new(new(0, 1, 0), 1), new(new(1, 1, 2), 1)];
        var local = TSplineSurface3d.FromHomogeneous(1, 1, [0, 1], [0, 1], unit.Runs, net);
        var turn = new Transform3d(new(10, 0, 20), new(0, 1, 0), new(0, 0, 1));
        var placed = local.PlaceCage(turn);
        await Assert.That(placed.Weights.SequenceEqual(local.Weights)).IsTrue();
        await Assert.That(placed.WeightedControls[1].Numerator.Y).IsEqualTo((1d / 49) * 49);
        await Assert.That(placed.WeightedControls[1].Numerator.X).IsEqualTo(490d);
        await Assert.That(local.WeightedControls[1].Numerator.X).IsEqualTo(1d);
        var expected = new Point3d(10 + 2d / 52, 2d / 52, 20 + 2d / 52);
        await Assert.That(placed.Evaluate(.5, .5).OffsetFrom(expected).Length).IsLessThan(1e-12);

        var slight = new Transform3d(default, new(1, 0, 0), new(1e-8, 1, 0), new(0, 0, 1));
        await Assert.That(unit.PlaceCage(slight).ControlPoints[2].X).IsEqualTo(1e-8);
        var far = unit.PlaceCage(Translation(new(100_000, -100_000, 100_000)));
        await Assert.That(far.ControlPoints[3]).IsEqualTo(new Point3d(100_001, -99_999, 100_000));
    }

    [Test]
    public async Task Should_refuse_invalid_frames_local_edit_limits_and_overflow_during_reweighting()
    {
        var local = TSplineSurface3d.CreateFlat(1, 1, 1, 1, 1);
        foreach (var invalid in new[]
        {
            Translation(new(Math.BitIncrement(100_000), 0, 0)), Translation(new(0, double.NaN, 0)),
            new Transform3d(default, new(1, 0, 0), new(0, 1, 0), new(0, 0, -1)),
            new Transform3d(default, new(1.1, 0, 0), new(0, 1, 0)),
            new Transform3d(default, new(1, 0, 0), new(Math.BitIncrement(1e-8), 1, 0), new(0, 0, 1)),
            Transform3d.FromRowVectorMatrix([1, 0, 0, 1e-9, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1])
        })
            await Assert.That(() => BrepPrimitives.CreatePlacedTSplineSheet(local, invalid)).Throws<ArgumentException>();

        var high = TSplineSurface3d.CreateFlatGrid(1, 1, 1, 1, 5);
        var beyond = TSplineSurface3d.CreateFlatGrid(60_001, 1, 1, 1);
        await Assert.That(() => high.PlaceCage(default)).Throws<NotSupportedException>();
        await Assert.That(() => beyond.PlaceCage(default)).Throws<NotSupportedException>();
        var heavy = new TSplineSurface3d(1, 1, [0, 1], [0, 1], local.Runs, local.ControlPoints, [double.MaxValue, 1, 1, 1]);
        await Assert.That(() => heavy.PlaceCage(Translation(new(2, 0, 0)))).Throws<ArgumentException>();
        await Assert.That(() => BrepPrimitives.CreatePlacedTSplineSheet(local, default, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static Transform3d Translation(Point3d corner) => new(corner, new(1, 0, 0), new(0, 1, 0));
}
