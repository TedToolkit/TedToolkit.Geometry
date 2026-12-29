// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts solidcore-ops/tests/blend.rs::a_round_runs_through_lines_and_arcs_just_off_tangent (#30357).

using System.Text.Json;
using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepOperationsTests;

internal sealed class ChannelRimRoundTests
{
    [Test]
    [Arguments(0d, 5d)]
    [Arguments(0d, 12d)]
    [Arguments(0d, 16d)]
    [Arguments(.01, 5d)]
    [Arguments(.01, 12d)]
    [Arguments(.01, 16d)]
    [Arguments(.0769, 5d)]
    [Arguments(.0769, 12d)]
    [Arguments(.0769, 16d)]
    [Arguments(.1, 5d)]
    [Arguments(.1, 12d)]
    [Arguments(.1, 16d)]
    [Arguments(.2, 5d)]
    [Arguments(.2, 12d)]
    [Arguments(.2, 16d)]
    [Arguments(-.01, 5d)]
    [Arguments(-.01, 12d)]
    [Arguments(-.01, 16d)]
    [Arguments(-.0769, 5d)]
    [Arguments(-.0769, 12d)]
    [Arguments(-.0769, 16d)]
    [Arguments(-.1, 5d)]
    [Arguments(-.1, 12d)]
    [Arguments(-.1, 16d)]
    [Arguments(-.2, 5d)]
    [Arguments(-.2, 12d)]
    [Arguments(-.2, 16d)]
    public Task Should_round_the_five_inner_edges_across_line_arc_joins(double kink, double radius,
        CancellationToken cancellationToken) => CheckRound(kink, radius, false, cancellationToken);

    [Test]
    public Task Should_round_a_rotated_channel_in_reverse_order_after_record_replay(CancellationToken cancellationToken) =>
        CheckRound(.0769, 12, true, cancellationToken);

    private static async Task CheckRound(double kink, double radius, bool replay, CancellationToken cancellationToken)
    {
        var frame = Frame3d.Identity;
        if (replay && !Frame3d.TryCreate(new(12, -30, 8), new(0, 1, 0), new(0, 0, 1), out frame))
            throw new InvalidOperationException("Cannot place the channel.");
        var (stock, arcRadius, edges) = Channel(kink, frame);
        var before = stock.GetVolume(1e-8);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        if (replay)
        {
            Array.Reverse(edges);
            input = RoundTrip(input);
        }
        var rounds = edges.Select(edge => new BrepEdgeRound(edge, radius)).ToArray();
        if (!BrepOperations.TryRoundSelectedEdgesWithRefusal(input, rounds, out var result, out var made,
                out var refusal, cancellationToken))
            throw new InvalidOperationException($"Channel kink {kink}, radius {radius} refused ({refusal}).");

        await Assert.That(refusal).IsNull();
        await Assert.That(result.Faces.Length).IsEqualTo(19);
        await Assert.That(made.Length).IsEqualTo(5);
        var indices = made.Select(face => face.Index).ToArray();
        await Assert.That(indices.SequenceEqual(indices.Distinct().Order())).IsTrue();
        await Assert.That(indices.All(i => (uint)i < result.Faces.Length)).IsTrue();
        var body = BrepConverter.ToKernel(replay ? RoundTrip(result) : result, validateTopology: true);
        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.CheckBrep(BrepValidationLevel.Full, cancellationToken: cancellationToken).IsValid).IsTrue();
        await Assert.That(body.CheckOutwardSolid(cancellationToken: cancellationToken).IsOutward).IsTrue();

        var expected = RemovedVolume(kink, arcRadius, radius);
        var removed = before - body.GetVolume(1e-8);
        await Assert.That(Math.Abs(removed - expected) / Math.Max(1, Math.Abs(expected))).IsLessThan(1e-8)
            .Because($"removed {removed:R}, expected {expected:R}");
    }

    [Test]
    public async Task Should_refuse_a_round_wider_than_the_wall_and_honor_cancellation(CancellationToken cancellationToken)
    {
        var (stock, _, edges) = Channel(.0769, Frame3d.Identity);
        var input = BrepConverter.ToRecordWithRadialUses(stock);
        var before = JsonSerializer.Serialize(input);
        var wide = edges.Select(edge => new BrepEdgeRound(edge, 21)).ToArray();
        var accepted = BrepOperations.TryRoundSelectedEdgesWithRefusal(input, wide, out var result, out var made,
            out _, cancellationToken);
        await Assert.That(accepted).IsFalse();
        await Assert.That(result).IsNull();
        await Assert.That(made.Length).IsEqualTo(0);
        var valid = edges.Select(edge => new BrepEdgeRound(edge, 12)).ToArray();
        await Assert.That(() => BrepOperations.TryRoundSelectedEdgesWithRefusal(input, valid, out _, out _, out _, new(true)))
            .Throws<OperationCanceledException>();
        await Assert.That(JsonSerializer.Serialize(input)).IsEqualTo(before);
    }

    private static BrepRecord RoundTrip(BrepRecord record) =>
        JsonSerializer.Deserialize<BrepRecord>(JsonSerializer.Serialize(record))!;

    private static (Brep Body, double ArcRadius, BrepEdgeId[] Edges) Channel(double kink, Frame3d frame)
    {
        const double quarter = Math.PI / 4;
        var inner = quarter + kink * Math.PI / 180;
        var right = Arc(new(140, 40), new(100, 0), new(100, 40), inner, -1);
        var loop = new PlanarProfileLoop([
            new ProfileLine(new(140, 200), new(140, 40)),
            right,
            new ProfileLine(new(100, 0), new(-100, 0)),
            Arc(new(-100, 0), new(-140, 40), new(-100, 40), inner, -1),
            new ProfileLine(new(-140, 40), new(-140, 200)),
            new ProfileLine(new(-140, 200), new(-160, 200)),
            new ProfileLine(new(-160, 200), new(-160, 40)),
            Arc(new(-160, 40), new(-100, -20), new(-100, 40), quarter, 1),
            new ProfileLine(new(-100, -20), new(100, -20)),
            Arc(new(100, -20), new(160, 40), new(100, 40), quarter, 1),
            new ProfileLine(new(160, 40), new(160, 200)),
            new ProfileLine(new(160, 200), new(140, 200)),
        ]);
        var stock = BrepPrimitives.CreateProfilePrism(new(loop), frame, 0, 100);
        var mid = 40 - 40 * Math.Sin(quarter);
        Point3d[] picks = [new(140, 120, 100), new(140 - mid, mid, 100), new(0, 0, 100),
            new(mid - 140, mid, 100), new(-140, 120, 100)];
        var edges = Enumerable.Range(0, stock.Edges.Length).Select(i => new BrepEdgeId(i)).ToArray();
        var selected = picks.Select(p => edges.MinBy(e =>
            stock.ClosestPointOnEdge(e, frame.ToWorld(p))?.Distance ?? double.PositiveInfinity));
        return (stock, right.Radius, selected.ToArray());

        // arc_past_chord chooses a positive sweep. The portable loop traverses its two inner arcs backwards.
        static ProfileArc Arc(Point2d a, Point2d b, Point2d c, double half, int sense)
        {
            var midpoint = new Point2d((a.X + b.X) / 2, (a.Y + b.Y) / 2);
            var radius = a.DistanceTo(b) / 2 / Math.Sin(half);
            var back = radius * Math.Cos(half) / midpoint.DistanceTo(c);
            var center = new Point2d(midpoint.X + (c.X - midpoint.X) * back, midpoint.Y + (c.Y - midpoint.Y) * back);
            return new(center, radius, Math.Atan2(a.Y - center.Y, a.X - center.X), sense * 2 * half);
        }
    }

    // The round removes a strip below the top. At offset s, intersect the shifted lines and
    // circular arcs to find the strip length. Integrate its depth on the pin's eight panels.
    private static double RemovedVolume(double kink, double arcRadius, double radius)
    {
        var t = kink * Math.PI / 180;
        var side = kink < 0 ? -1 : 1;
        const double width = Math.PI / 2 / 8;
        var sum = 0d;
        for (var panel = 0; panel < 8; panel++)
        foreach (var node in GaussLegendreRule.GetNodes(16))
        {
            var (angle, weight) = node.MapTo(panel * width, (panel + 1) * width);
            var s = radius * (1 - Math.Cos(angle));
            var turn = arcRadius + s;
            var off = arcRadius * Math.Cos(t) + s;
            var x = Math.Sqrt(Math.Max(0, turn * turn - off * off));
            var grown = x - arcRadius * Math.Abs(Math.Sin(t));
            var lines = 2 * 160 + 200 - 4 * side * grown;
            var arcs = turn * (Math.PI + 4 * side * Math.Asin(x / turn));
            var sin = Math.Sin(angle);
            sum += weight * (lines + arcs) * radius * (1 - sin) * radius * sin;
        }
        return sum;
    }
}
