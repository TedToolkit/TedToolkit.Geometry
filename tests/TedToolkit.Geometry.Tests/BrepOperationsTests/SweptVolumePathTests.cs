// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// solidcore-ops/tests/swept_volume.rs::{an_end_mill_taken_round_a_rounded_corner,
// an_arc_of_a_box_is_refused_by_name}.

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class SweptVolumePathTests
{
    [Test]
    [Arguments(1)]
    [Arguments(-1)]
    public async Task Should_cut_the_rounded_corner_without_turning_the_tool(int side, CancellationToken cancellationToken)
    {
        var origin = new Vector3d(20, 10 * side, -3);
        var mill = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(Frame3d.Identity.Translate(origin), 3, 20));
        var plate = BrepConverter.ToRecord(BrepPrimitives.CreateBox(
            Frame3d.Identity.Translate(new(0, side == 1 ? 0 : -60, -15)), 60, 60, 15));
        var before = JsonSerializer.Serialize(mill);
        var axis = new Vector3d(0, 0, side);
        var tool = BrepOperations.SweptVolumeAlong(mill, [
            new SweptVolumeMove.Line(new(20, 0, 0)),
            new SweptVolumeMove.Arc(new(40, 20 * side, 0), axis, Math.PI / 2),
            new SweptVolumeMove.Line(new(0, 20 * side, 0)),
            new SweptVolumeMove.Arc(new(40, 40 * side, 0), axis, Math.PI / 2),
        ], cancellationToken);
        await Assert.That(JsonSerializer.Serialize(mill)).IsEqualTo(before);
        var reopened = JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(tool))!;
        var cut = BrepOperations.Boolean(plate, reopened, BrepBooleanOperation.Difference, cancellationToken: cancellationToken);
        foreach (var record in new[] { reopened, cut })
        {
            record.ValidateTopology(requireMatchingTrimParameters: true);
            await Assert.That(BrepOperations.Check(record, BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid).IsTrue();
            var solid = BrepConverter.ToKernel(record);
            await Assert.That(solid.IsManifoldSolid).IsTrue();
            await Assert.That(solid.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward).IsTrue();
        }
        // Two straight runs and two quarter turns share their end discs. Only the two terminal halves remain.
        var area = 6 * (40 + 10 * Math.PI) + 9 * Math.PI;
        var expected = 60 * 60 * 15 - 3 * area;
        await Assert.That(BrepOperations.Measure(reopened, 1e-10).Volume).IsEqualTo(20 * area).Within(1e-6);
        await Assert.That(BrepOperations.Measure(cut, 1e-10).Volume).IsEqualTo(expected).Within(1e-6 * expected);
    }

    [Test]
    public async Task Should_require_a_parallel_axis_and_a_resolvable_turn()
    {
        var frame = Frame3d.Identity.Translate(new(10, 0, 0));
        var box = BrepConverter.ToRecord(BrepPrimitives.CreateBox(frame, 1, 1, 1));
        var mill = BrepConverter.ToRecord(BrepPrimitives.CreateCylinder(frame, 3, 5));
        var turn = new SweptVolumeMove.Arc(default, new(0, 0, 1), 1);
        var error = await Assert.That(() => BrepOperations.SweptVolumeAlong(box, [turn])).Throws<NotSupportedException>();
        await Assert.That(error!.Message).Contains("revolution");
        await Assert.That(() => BrepOperations.SweptVolumeAlong(mill, [])).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.SweptVolumeAlong(mill, [turn with { Axis = default }]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.SweptVolumeAlong(mill, [turn with { AngleRadians = Math.Tau }]))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BrepOperations.SweptVolumeAlong(mill, [turn with { Axis = new(0, 1, 0) }]))
            .Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.SweptVolumeAlong(mill, [turn with { Center = new(8, 0, 0) }]))
            .Throws<NotSupportedException>();
        await Assert.That(() => BrepOperations.SweptVolumeAlong(mill, [turn], new(true))).Throws<OperationCanceledException>();
        var ok = BrepOperations.SweptVolumeAlong(mill, [turn with { Axis = new(0, 0, 4) }]);
        await Assert.That(BrepOperations.Measure(ok, 1e-10).Volume).IsEqualTo(5 * (60 + 9 * Math.PI)).Within(1e-6);
    }
}
