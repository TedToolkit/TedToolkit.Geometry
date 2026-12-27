// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays doc/src/tspline_surface.rs::{a_definition_round_trips_and_its_edits_go_through_the_cage,
// hostile_saved_definitions_are_refused} through the portable Geometry representation.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class TSplineDefinitionParityTests
{
    [Test]
    public async Task Should_replay_the_local_definition_before_and_after_a_complete_edit()
    {
        var local = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var placement = new Transform3d(new(85, -50, 7), new(0, 1, 0), new(0, 0, 1));
        var saved = SurfaceConverter.ToSheetDefinition(local, placement);
        string json = JsonSerializer.Serialize(saved);
        var copy = JsonSerializer.Deserialize<TSplineSheetDefinitionRecord>(json)
            ?? throw new InvalidOperationException("Missing T-spline definition.");
        var (restored, frame) = SurfaceConverter.ReadSheetDefinition(copy);
        await Assert.That(frame).IsEqualTo(placement);
        await Assert.That(restored.ControlPoints.SequenceEqual(local.ControlPoints)).IsTrue();
        await Assert.That(restored.GetNearestControlPointIndex(new(-30, -30, 0)) ?? -1).IsEqualTo(8);
        await Assert.That(() => restored.MoveControlPoints([new(0, new(0, 0, 1))])).Throws<ArgumentException>();
        await Assert.That(() => restored.SplitCells([])).Throws<ArgumentException>();
        await Assert.That(() => restored.MergeCells([new(.5, .5)])).Throws<ArgumentException>();

        var refined = restored.SplitCells([new(1.5, 1.5)]);
        var split = SurfaceConverter.ToSheetDefinition(refined, frame);
        await Assert.That(split.LocalCage.Controls.Length).IsEqualTo(54);
        var replay = SurfaceConverter.ReadSheetDefinition(split);
        var merged = replay.LocalCage.MergeCells([new(1.25, 1.25), new(1.75, 1.25), new(1.25, 1.75), new(1.75, 1.75)]);
        await Assert.That(JsonSerializer.Serialize(SurfaceConverter.ToSheetDefinition(merged, replay.Placement))).IsEqualTo(json);
        var sheet = SurfaceConverter.RebuildTSplineSheet(copy);
        await Assert.That(sheet.Faces.Length).IsEqualTo(1);
        await Assert.That(sheet.Faces[0].Surface.Evaluate(2, 2).OffsetFrom(new(85, 0, 37)).Length).IsLessThan(1e-9);
        await Assert.That(JsonSerializer.Serialize(saved)).IsEqualTo(json);
    }

    [Test]
    public async Task Should_reject_hostile_saved_frames_and_cages_before_rebuilding_a_sheet()
    {
        var local = TSplineSurface3d.CreateFlat(100, 60, 4, 4);
        var saved = SurfaceConverter.ToSheetDefinition(local, default);
        var net = saved.LocalCage;
        await Assert.That(() => SurfaceConverter.ReadSheetDefinition(saved with { ZAxis = new(0, 0, -1) })).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.ReadSheetDefinition(saved with { Origin = new(0, double.NaN, 0) })).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.ReadSheetDefinition(saved with { Origin = new(0, 0, 100_001) })).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.ReadSheetDefinition(saved with { LocalCage = null! })).Throws<ArgumentException>();
        await Assert.That(() => SurfaceConverter.RebuildTSplineSheet(saved, cancellationToken: new(true))).Throws<OperationCanceledException>();

        TSplineSurfaceRecord[] invalid =
        [
            net with { Controls = net.Controls.RemoveAt(0) },
            net with { Controls = net.Controls.SetItem(0, new(double.NaN, 0, 0)) },
            net with { Controls = net.Controls.SetItem(0, new(0, 0, -100_001)) },
            net with { Runs = net.Runs.Add(new(true, 99, 0, 1)) },
            net with { Weights = net.Weights.SetItem(0, -1) },
            net with { KnotsU = [.. Enumerable.Repeat(0d, 1025)] },
            net with { DegreeU = 5, DegreeV = 5 },
        ];
        foreach (var bad in invalid)
            await Assert.That(() => SurfaceConverter.ReadSheetDefinition(saved with { LocalCage = bad })).Throws<ArgumentException>();
        await Assert.That(() => JsonSerializer.Deserialize<TSplineSheetDefinitionRecord>("{}")).Throws<JsonException>();
        await Assert.That(() => JsonSerializer.Deserialize<TSplineSheetDefinitionRecord>(
            JsonSerializer.Serialize(saved).Insert(1, "\"Unknown\":1,"))).Throws<JsonException>();
    }

    [Test]
    public async Task Should_keep_the_supplied_normal_and_validate_the_local_budget_before_placement()
    {
        var local = TSplineSurface3d.CreateFlat(20, 20, 2, 2);
        var frame = new Transform3d(new(100_000, 0, 0), new(1, 0, 0), new(0, 1, 0), new(0, 0, 1 + 1e-10));
        var saved = SurfaceConverter.ToSheetDefinition(local, frame);
        var (restored, placement) = SurfaceConverter.ReadSheetDefinition(saved);
        await Assert.That(placement.ZAxis).IsEqualTo(frame.ZAxis);
        await Assert.That(restored.ControlPoints[12]).IsEqualTo(new Point3d(10, 10, 0));
        await Assert.That(SurfaceConverter.RebuildTSplineSheet(saved).Faces[0].Surface.Evaluate(1, 1)
            .OffsetFrom(new(100_010, 10, 0)).Length).IsLessThan(1e-9);
        var kernelOnly = TSplineSurface3d.CreateFlatGrid(1, 1, 1, 1, 5);
        await Assert.That(() => SurfaceConverter.ToSheetDefinition(kernelOnly, default)).Throws<NotSupportedException>();
    }
}
