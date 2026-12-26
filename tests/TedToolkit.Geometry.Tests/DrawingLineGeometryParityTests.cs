// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class DrawingLineGeometryParityTests
{
    // cad-geom/src/vec_geom.rs::a_polyline_breaks_only_where_it_enters_the_padded_rectangle.
    [Test]
    public async Task Should_keep_only_outside_stretches_and_the_rectangle_boundary()
    {
        Point2d[] rectangle = [new(-2, -1), new(2, -1), new(2, 1), new(-2, 1)];
        var runs = DrawingLineGeometry.ClipOutsideRectangle([new(-6, 0), new(-5, 0), new(5, 0), new(6, 0)], rectangle, 1);
        await Assert.That(runs.Length).IsEqualTo(2);
        await Assert.That(runs[0].Points.SequenceEqual([new(-6, 0), new(-5, 0), new(-3, 0)])).IsTrue();
        await Assert.That(runs[1].Points.SequenceEqual([new(3, 0), new(5, 0), new(6, 0)])).IsTrue();
        Point2d[] along = [new(-4, 2), new(4, 2)];
        var boundary = DrawingLineGeometry.ClipOutsideRectangle(along, rectangle, 1);
        await Assert.That(boundary.Length).IsEqualTo(1);
        await Assert.That(boundary[0].Points.SequenceEqual(along)).IsTrue();
        await Assert.That(DrawingLineGeometry.ClipOutsideRectangle([new(0, 0), new(2, 1)], rectangle, 1).IsEmpty).IsTrue();

        Point2d[] tilted = [.. rectangle.Select(Rotate)];
        var rotated = DrawingLineGeometry.ClipOutsideRectangle([Rotate(new(0, 3)), default, Rotate(new(0, -3))], tilted, 1);
        await Assert.That(rotated.Length).IsEqualTo(2);
        await Assert.That(rotated[0].Points[^1].DistanceTo(Rotate(new(0, 2)))).IsLessThan(1e-12);
        await Assert.That(rotated[1].Points[0].DistanceTo(Rotate(new(0, -2)))).IsLessThan(1e-12);
        var degenerate = DrawingLineGeometry.ClipOutsideRectangle(along, [default, new(1e-10, 0), new(1e-10, 1), new(0, 1)], 1);
        await Assert.That(degenerate.Length).IsEqualTo(1);
        await Assert.That(degenerate[0].Points.SequenceEqual(along)).IsTrue();

        static Point2d Rotate(Point2d p) => new(.6 * p.X - .8 * p.Y, .8 * p.X + .6 * p.Y);
    }

    // cad-geom/src/view_orientation.rs::line_alignment_keeps_the_nearest_half_turn_and_existing_quarter_turn.
    [Test]
    [Arguments(false, 0d, 0d, 315d)]
    [Arguments(true, 0d, 0d, 45d)]
    [Arguments(false, 90d, 0d, 45d)]
    [Arguments(false, 0d, 200d, 135d)]
    [Arguments(false, 0d, 720d, 315d)]
    public async Task Should_align_the_edge_in_either_direction_to_the_nearest_rotation(bool vertical,
        double quarter, double current, double expected)
    {
        var edge = (new Point2d(0, 0), new Point2d(1, 1));
        await Assert.That(DrawingLineGeometry.TryGetAlignedRotation(edge, vertical, quarter, current, out var angle, out var refusal)).IsTrue();
        await Assert.That(refusal).IsEqualTo(DrawingLineAlignmentRefusal.None);
        await Assert.That(angle).IsEqualTo(expected);
        await Assert.That(DrawingLineGeometry.TryGetAlignedRotation((edge.Item2, edge.Item1), vertical, quarter, current, out angle, out _)).IsTrue();
        await Assert.That(angle).IsEqualTo(expected);
    }

    [Test]
    public async Task Should_keep_first_longest_straight_edge_and_clockwise_tie()
    {
        var first = (new Point2d(0, 0), new Point2d(3, 4));
        var same = (new Point2d(0, 0), new Point2d(0, 5));
        await Assert.That(DrawingLineGeometry.TryGetLongestStraight([(default, default), first, same], out var edge, out _)).IsTrue();
        await Assert.That(edge).IsEqualTo(first);
        await Assert.That(DrawingLineGeometry.TryGetLongestStraight([], out _, out var refusal)).IsFalse();
        await Assert.That(refusal).IsEqualTo(DrawingLineAlignmentRefusal.NoStraightOuterEdge);
        await Assert.That(DrawingLineGeometry.TryGetLongestStraight([(default, default)], out _, out refusal)).IsFalse();
        await Assert.That(refusal).IsEqualTo(DrawingLineAlignmentRefusal.NoStraightOuterEdge);
        await Assert.That(DrawingLineGeometry.TryGetLongestStraight([first, (default, new(double.PositiveInfinity, 0))], out _, out refusal)).IsFalse();
        await Assert.That(refusal).IsEqualTo(DrawingLineAlignmentRefusal.NonfiniteOuterEdge);
        await Assert.That(DrawingLineGeometry.TryGetAlignedRotation((default, new(0, 1)), false, 0, 0, out var angle, out refusal)).IsTrue();
        await Assert.That(angle).IsEqualTo(270d);
        await Assert.That(DrawingLineGeometry.TryGetAlignedRotation((default, default), false, 0, 0, out _, out refusal)).IsFalse();
        await Assert.That(refusal).IsEqualTo(DrawingLineAlignmentRefusal.NoLineDirection);
        await Assert.That(DrawingLineGeometry.TryGetAlignedRotation(first, false, double.NaN, 0, out _, out refusal)).IsFalse();
        await Assert.That(refusal).IsEqualTo(DrawingLineAlignmentRefusal.NonfiniteAlignment);
        await Assert.That(DrawingLineGeometry.TryGetAlignedRotation(first, false, 0, double.PositiveInfinity, out _, out refusal)).IsFalse();
        await Assert.That(refusal).IsEqualTo(DrawingLineAlignmentRefusal.NonfiniteAlignment);
    }
}
