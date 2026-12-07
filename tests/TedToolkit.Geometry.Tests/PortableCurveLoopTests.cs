// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the closed-curve-at-a-vertex regression in SolidCore's topology/trimming_tools.rs. See NOTICE.

using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortableCurveLoopTests
{
    [Test]
    public async Task Should_take_the_correct_turn_at_a_shared_vertex_in_every_square_first_order()
    {
        var square = Square();
        CurveRecord[] curves = [.. square, new SplineCurveRecord(1,
            [default, new(2, 1, 0), new(1, 2, 0), default], [0, 0, 1, 2, 3, 3], [])];
        var checkedCount = 0;
        foreach (var order in Orders(curves.Length).Where(order => order[0] != 4))
        {
            var records = order.Select(index => curves[index]).ToArray();
            var label = string.Join(",", order);
            await Assert.That(CurveOperations.TryOrderLoops(records, out var result, 1e-6)).IsTrue().Because(label);
            var uses = result!.Curves.ToArray();
            var indices = uses.Select(use => order[use.CurveIndex]).ToArray();
            var expected = Enumerable.Range(order[0], 5).Select(i => i % 5);
            await Assert.That(indices.SequenceEqual(expected)).IsTrue().Because(label);
            await Assert.That(result.CurveCounts.SequenceEqual(new[] { 5 })).IsTrue().Because(label);
            await Assert.That(uses.All(use => use.Reversed == (order[use.CurveIndex] == 4))).IsTrue().Because(label);
            checkedCount++;
        }
        var expectedCount = (await LoftCircleMatchingTests.ReadNative())["portable-loops-touching"][0];
        await Assert.That(checkedCount).IsEqualTo((int)expectedCount);
    }

    [Test]
    public async Task Should_keep_short_edges_forward_at_a_shared_vertex()
    {
        var reference = (await LoftCircleMatchingTests.ReadNative())["portable-loops-collapsed"];
        var row = 0;
        foreach (var width in new[] { 1e-9, 1e-7, 9.9e-7 })
        {
            var rim = new Coordinate3(width, 0, 1);
            CurveRecord[] profile =
            [
                new SegmentRecord(new(1, 0, 0), rim), new SegmentRecord(default, new(1, 0, 0)),
                new SegmentRecord(default, new(0, 0, 1)), new SegmentRecord(rim, new(0, 0, 1)),
            ];
            foreach (var tolerance in new[] { 1e-6, 1e-5 })
            {
                await Assert.That(CurveOperations.TryOrderLoops(profile, out var result, tolerance)).IsTrue();
                var uses = result!.Curves.ToArray();
                await Assert.That(result.CurveCounts.SequenceEqual(new[] { 4 })).IsTrue();
                foreach (var use in uses)
                {
                    await Assert.That(use.CurveIndex).IsEqualTo((int)reference[row++]);
                    await Assert.That(use.Reversed).IsEqualTo(reference[row++] != 0);
                }
            }
        }
        await Assert.That(row).IsEqualTo(reference.Length);
    }

    [Test]
    public async Task Should_order_disjoint_line_and_circle_loops_and_preserve_endpoint_connections()
    {
        var square = Square();
        var circle = new CircleRecord(new(8, 1, 0), new(1, 0, 0), new(0, 1, 0), 1);
        CurveRecord[] input = [square[2], circle, square[0], square[3], square[1]];
        await Assert.That(CurveOperations.TryOrderLoops(input, out var result)).IsTrue();
        var actual = result!.Curves.ToArray();
        var counts = result.CurveCounts.ToArray();
        var native = (await LoftCircleMatchingTests.ReadNative())["portable-loops-mixed"];
        await Assert.That(actual.Select(use => (double)use.CurveIndex).Concat(counts.Select(count => (double)count))
            .SequenceEqual(native)).IsTrue();
        var geometry = input.Select(CurveConverter.ToKernel).ToArray();
        var begin = 0;
        foreach (var count in counts)
        {
            for (var i = 0; i < count; i++)
            {
                var from = actual[begin + i];
                var to = actual[begin + (i + 1) % count];
                var a = geometry[from.CurveIndex];
                var b = geometry[to.CurveIndex];
                var end = a.Evaluate(from.Reversed ? a.DomainStart : a.DomainEnd);
                var next = b.Evaluate(to.Reversed ? b.DomainEnd : b.DomainStart);
                await Assert.That(end.OffsetFrom(next).Length).IsLessThan(2e-13);
            }
            begin += count;
        }
        await Assert.That(Math.Abs(result.Plane.Normal.Z)).IsEqualTo(1).Within(2e-14);
    }

    [Test]
    public async Task Should_refuse_open_nonplanar_and_single_record_inputs()
    {
        var first = new CircleRecord(new(8, 1, 0), new(1, 0, 0), new(0, 1, 0), 1);
        var second = first with { Center = new(8, 1, 1) };
        var expected = (await LoftCircleMatchingTests.ReadNative())["portable-loops-refusals"];
        await Assert.That(expected.SequenceEqual(new double[] { 1, 1, 1 })).IsTrue();
        await Assert.That(CurveOperations.TryOrderLoops(Square().AsSpan(0, 3), out _)).IsFalse();
        await Assert.That(CurveOperations.TryOrderLoops([first, second], out _)).IsFalse();
        await Assert.That(CurveOperations.TryOrderLoops([first], out _)).IsFalse();
    }

    private static SegmentRecord[] Square()
    {
        Coordinate3[] points = [default, new(4, 0, 0), new(4, 4, 0), new(0, 4, 0)];
        return
        [
            new(points[0], points[1]), new(points[1], points[2]),
            new(points[2], points[3]), new(points[3], points[0]),
        ];
    }

    private static IEnumerable<int[]> Orders(int count)
    {
        IEnumerable<int[]> orders = [Array.Empty<int>()];
        for (var i = 0; i < count; i++)
            orders = orders.SelectMany(order => Enumerable.Range(0, count).Where(index => !order.Contains(index)),
                (order, index) => (int[])[.. order, index]);
        return orders;
    }
}
