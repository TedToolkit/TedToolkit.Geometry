// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays doc/src/tspline_surface.rs::{local_spline,nearest_point,moved,placed_spline}
// and solidcore-nurbs/src/tspline/cage.rs::Edges::of with a nonexact projection.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineAuthoredWeightParityTests
{
    [Test]
    public async Task Should_keep_the_first_visible_control_on_an_authored_tie_through_replay_and_moves()
    {
        var local = WeightedSquare(.1, 3);
        var json = JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(local));
        var record = JsonSerializer.Deserialize<SurfaceRecord>(json) ?? throw new InvalidOperationException("Missing cage.");
        var restored = (TSplineSurface3d)SurfaceConverter.ToKernel(record);
        // Weighting and dividing .1 by 3 would move it one ULP away from
        // the midpoint and let control 1 win the pick before the first edit.
        var place = new Transform3d(new(-.1, 0, 0), new(1, 0, 0), new(0, 1, 0));
        await Assert.That(restored.ControlPoints[0].X).IsEqualTo(.1);
        await Assert.That(restored.GetNearestControlPointIndex(new(.05, 0, 0)) ?? -1).IsEqualTo(0);
        await Assert.That(restored.GetNearestControlPointIndex(new(-.05, 0, 0), place) ?? -1).IsEqualTo(0);
        var shifted = restored.MovePickedControlPoints([new(-.05, 0, 0)], new(0, 0, .1), place);
        await Assert.That(shifted.ControlPoints[0]).IsEqualTo(new Point3d(.1, 0, .1));
        await Assert.That(shifted.ControlPoints[1]).IsEqualTo(default(Point3d));
        var returned = shifted.MoveControlPoints([new(0, new(0, 0, -.1))]);
        await Assert.That(JsonSerializer.Serialize<SurfaceRecord>(SurfaceConverter.ToRecord(returned))).IsEqualTo(json);
        var target = restored.MovePickedControlPointsTo([new(.05, 0, 0)], [default]);
        await Assert.That(target.ControlPoints[0]).IsEqualTo(default(Point3d));
        await Assert.That(restored.ControlPoints[0].X).IsEqualTo(.1);
    }

    [Test]
    public async Task Should_use_the_checked_weighted_projection_for_geometry_and_kernel_edits()
    {
        var local = WeightedSquare(.1, 3);
        var projected = Math.BitIncrement(.1);
        await Assert.That(local.WeightedControls[0].Numerator.X).IsEqualTo(.30000000000000004);
        await Assert.That(local.Evaluate(0, 0).X).IsEqualTo(projected);
        await Assert.That(local.ToTensor().ControlPoints[0].X).IsEqualTo(projected);
        var cage = TSplineSurface3d.FromHomogeneous(1, 1, local.KnotsU, local.KnotsV, local.Runs, local.WeightedControls);
        await Assert.That(cage.ControlPoints[0].X).IsEqualTo(projected);
        await Assert.That(cage.GetNearestControlPointIndex(new(.05, 0, 0)) ?? -1).IsEqualTo(1);

        var place = new Transform3d(new(-.1, 0, 0), new(1, 0, 0), new(0, 1, 0));
        await Assert.That(local.PlaceCage(place).WeightedControls[0].Numerator.X).IsEqualTo((projected - .1) * 3);
        var split = local.SplitCells([new(.5, .5)]);
        await Assert.That(split.ControlPoints[0].X).IsEqualTo(projected);
        await Assert.That(split.ControlPoints[1].X).IsEqualTo(projected * .5);
        var merged = split.MergeCells([new(.25, .25), new(.75, .25), new(.25, .75), new(.75, .75)]);
        await Assert.That(merged.ControlPoints[0].X).IsEqualTo(projected);
        await Assert.That(local.ControlPoints[0].X).IsEqualTo(.1);
    }

    [Test]
    public async Task Should_enforce_the_authored_coordinate_limit_before_rounding_the_net()
    {
        // (100000 * .69) / .69 is just outside the authoring limit.
        var local = WeightedSquare(100_000, .69);
        await Assert.That(local.GetNearestControlPointIndex(new(100_000, 0, 0)) ?? -1).IsEqualTo(0);
        await Assert.That(local.PlaceCage(default).ControlPoints[0].X).IsGreaterThan(100_000d);
        await Assert.That(() => local.MoveControlPoints([new(0, new(1, 0, 0))])).Throws<NotSupportedException>();
        await Assert.That(() => WeightedSquare(.1, double.MaxValue).PlaceCage(
            new Transform3d(new(2, 0, 0), new(1, 0, 0), new(0, 1, 0)))).Throws<ArgumentException>();
    }

    private static TSplineSurface3d WeightedSquare(double x, double weight) =>
        new(1, 1, [0, 1], [0, 1], TSplineSurface3d.CreateFlat(1, 1, 1, 1, 1).Runs,
            [new(x, 0, 0), default, new(x, 1, 0), new(0, 1, 0)], [weight, 1, 1, 1]);
}
