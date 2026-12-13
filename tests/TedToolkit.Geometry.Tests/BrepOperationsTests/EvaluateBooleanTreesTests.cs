// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class EvaluateBooleanTreesTests
{
    /// <summary>Returns an evaluated leaf first and keeps the relative order of unused operands.</summary>
    [Test]
    public async Task Should_keep_original_order_for_unused_operands()
    {
        var empty = CreateEmptyBody();
        var input = new[] { AsRecord(empty, 1e-5), AsRecord(empty, 2e-5), AsRecord(empty, 3e-5) };
        var output = BrepOperations.EvaluateBooleanTrees(input, [BrepBooleanToken.Operand(2)]);

        await Assert.That(output.Length).IsEqualTo(3);
        await Assert.That(ReadTolerance(output[0])).IsEqualTo(3e-5);
        await Assert.That(ReadTolerance(output[1])).IsEqualTo(1e-5);
        await Assert.That(ReadTolerance(output[2])).IsEqualTo(2e-5);
        await Assert.That(ReadTolerance(input[0])).IsEqualTo(1e-5);
        await Assert.That(ReadTolerance(input[1])).IsEqualTo(2e-5);
        await Assert.That(ReadTolerance(input[2])).IsEqualTo(3e-5);
    }

    /// <summary>Combines distinct value-equal records and accepts a present exterior-only result.</summary>
    [Test]
    public async Task Should_return_one_result_when_distinct_equal_operands_are_combined()
    {
        var first = AsRecord(CreateEmptyBody(), 1e-5);
        var second = first with { };
        var input = new[] { first, second };
        await Assert.That(ReferenceEquals(first, second)).IsFalse();
        await Assert.That(first.Equals(second)).IsTrue();

        var output = BrepOperations.EvaluateBooleanTrees(input,
            [BrepBooleanToken.Operand(0), BrepBooleanToken.Operand(1), BrepBooleanToken.Operator(BrepBooleanOperation.Union)]);

        await Assert.That(output.Length).IsEqualTo(1);
        var body = BrepConverter.ToKernel(output[0], validateTopology: true);
        await Assert.That(body.Regions.Length).IsEqualTo(1);
        await Assert.That(body.Regions[0].IsExterior).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(0);
        await Assert.That(ReferenceEquals(input[0], first) && ReferenceEquals(input[1], second)).IsTrue();
    }

    /// <summary>Rejects an empty list, a missing operand, and an operand listed twice by reference.</summary>
    [Test]
    public async Task Should_require_present_distinct_input_records()
    {
        var record = AsRecord(CreateEmptyBody(), 1e-5);
        var first = BrepBooleanToken.Operand(0);
        var second = BrepBooleanToken.Operand(1);
        var union = BrepBooleanToken.Operator(BrepBooleanOperation.Union);
        await Assert.That(() => BrepOperations.EvaluateBooleanTrees([], [])).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.EvaluateBooleanTrees([record, null], [first])).Throws<ArgumentException>();
        await Assert.That(() => BrepOperations.EvaluateBooleanTrees([record, record], [first, second, union])).Throws<ArgumentException>();
    }

    /// <summary>Reports an excessive result count when a repeated leaf also leaves an absent slot.</summary>
    [Test]
    public async Task Should_report_excess_slots_before_missing_results()
    {
        var record = AsRecord(CreateEmptyBody(), 1e-5);
        var first = BrepBooleanToken.Operand(0);
        await Assert.That(() => BrepOperations.EvaluateBooleanTrees([record], [first, first])).Throws<ArgumentException>();
    }

    /// <summary>Rejects an absent result after a valid union consumed both referenced operands.</summary>
    [Test]
    public async Task Should_reject_a_missing_result_when_the_slot_count_fits()
    {
        var empty = CreateEmptyBody();
        var input = new[] { AsRecord(empty, 1e-5), AsRecord(empty, 2e-5) };
        var first = BrepBooleanToken.Operand(0);
        var second = BrepBooleanToken.Operand(1);
        var union = BrepBooleanToken.Operator(BrepBooleanOperation.Union);

        await Assert.That(() => BrepOperations.EvaluateBooleanTrees(input, [first, second, union, first]))
            .Throws<InvalidOperationException>();
        await Assert.That(ReadTolerance(input[0])).IsEqualTo(1e-5);
        await Assert.That(ReadTolerance(input[1])).IsEqualTo(2e-5);
    }

    private static Brep CreateEmptyBody()
    {
        var cube = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 1, 1);
        return Brep.Boolean(cube, cube, BrepBooleanOperation.Difference);
    }

    private static BrepRecord AsRecord(Brep body, double tolerance) =>
        BrepConverter.ToRecordWithRadialUses(body.WithTolerance(tolerance));

    private static double ReadTolerance(BrepRecord record) => BrepConverter.ToKernel(record, validateTopology: true).Tolerance;
}
