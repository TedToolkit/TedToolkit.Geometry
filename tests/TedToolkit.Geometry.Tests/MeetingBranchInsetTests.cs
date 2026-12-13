// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Replays issue_2350_shell_offset_construction.rs::square_boss_inset_by_half_its_width_stays_solid.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class MeetingBranchInsetTests
{
    [Test]
    [Arguments(2d)]
    [Arguments(4d)]
    public async Task A_positive_unresolved_boss_gap_names_its_original_wall_and_limiting_thickness(double depth)
    {
        const double wall = 1 - 5e-8;
        var stock = Stock(depth);
        var sides = new List<Point3d> { new(-1, 0, 11), new(1, 0, 11) };
        if (depth == 2) sides.AddRange([new(0, -1, 11), new(0, 1, 11)]);
        var witness = sides.Select(p => stock.FindFace(p)!.Value).MinBy(id => id.Index);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var error = await Assert.That(() => BrepOperations.Shell(input, -wall)).Throws<BrepOffsetWallsMeetAcrossException>();
        await Assert.That(error!.Face).IsEqualTo(witness);
        await Assert.That(error.Distance).IsEqualTo(wall);
        await Assert.That(error.LargestDistance).IsEqualTo(1d);
        var historyError = await Assert.That(() => BrepOperations.ShellWithHistory(input, -wall)).Throws<BrepOffsetWallsMeetAcrossException>();
        await Assert.That(historyError!.Face).IsEqualTo(witness);
        await Assert.That(input.Vertices.Length).IsEqualTo(stock.Vertices.Length);
    }

    [Test]
    [Arguments(.9)]
    [Arguments(1d)]
    [Arguments(1.00000005)]
    public async Task A_resolved_or_consumed_boss_keeps_the_correct_wall_volume(double wall)
    {
        var source = BrepConverter.ToRecordWithRadialUses(Stock(2));
        var record = BrepOperations.Shell(source, -wall);
        record.ValidateTopology(requireMatchingTrimParameters: true);
        var shell = BrepConverter.ToKernel(record, true);
        await Assert.That(shell.CheckBrep(BrepValidationLevel.Full).IsValid && shell.IsManifoldSolid).IsTrue();
        await Assert.That(shell.GetMaterialCensus()).IsEqualTo((1, 1));
        var baseCavity = (20 - 2 * wall) * (20 - 2 * wall) * (10 - 2 * wall);
        var width = Math.Max(0, 2 - 2 * wall);
        var expected = 4008 - baseCavity - 2 * width * width;
        await Assert.That(shell.GetVolume(1e-8)).IsEqualTo(expected).Within(1e-8 * expected);
    }

    private static Brep Stock(double depth)
    {
        var block = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-10, -10, 0)), 20, 20, 10);
        var boss = BrepPrimitives.CreateBox(Frame3d.Identity.Translate(new(-1, -depth / 2, 10)), 2, depth, 2);
        return Brep.Boolean(block, boss, BrepBooleanOperation.Union);
    }
}
