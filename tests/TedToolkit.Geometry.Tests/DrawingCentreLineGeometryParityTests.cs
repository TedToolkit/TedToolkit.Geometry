// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0

namespace TedToolkit.Geometry.Tests;

internal sealed class DrawingCentreLineGeometryParityTests
{
    [Test]
    public async Task Should_find_the_ends_of_unordered_collinear_points_and_keep_last_distance_ties()
    {
        // Native the_ends_of_points_on_one_line_are_found.
        Point2d[] line = [new(20, 10), new(40, 20), default, new(30, 15)];
        await Assert.That(DrawingCentreLineGeometry.TryGetLineEnds(line, out var ends)).IsTrue();
        await Assert.That(ends).IsEqualTo((2, 1));
        await Assert.That(DrawingCentreLineGeometry.TryGetLineEnds(line.AsSpan(1), out ends)).IsTrue();
        await Assert.That(ends).IsEqualTo((1, 0));
        await Assert.That(DrawingCentreLineGeometry.TryGetLineEnds([new(3, 4)], out ends)).IsTrue();
        await Assert.That(ends).IsEqualTo((0, 0));
        await Assert.That(DrawingCentreLineGeometry.TryGetLineEnds([], out _)).IsFalse();

        await Assert.That(DrawingCentreLineGeometry.TryGetLineEnds([default, default, default], out ends)).IsTrue();
        await Assert.That(ends).IsEqualTo((2, 2));
        await Assert.That(DrawingCentreLineGeometry.TryGetLineEnds([default, new(-1, 0), new(1, 0), new(-1, 0)], out ends)).IsTrue();
        await Assert.That(ends).IsEqualTo((3, 2));
    }

    [Test]
    public async Task Should_move_a_dragged_end_only_along_its_own_stroke()
    {
        // Native an_end_moves_only_along_its_own_stroke.
        var from = new Point2d(1, 1);
        var end = new Point2d(4, 5);
        await Assert.That(DrawingCentreLineGeometry.TryGetAlongDisplacement(from, end, new(3, 4), out var along)).IsTrue();
        await Assert.That(along).IsEqualTo(5d).Within(1e-12);
        await Assert.That(DrawingCentreLineGeometry.TryGetAlongDisplacement(from, end, new(4, -3), out along)).IsTrue();
        await Assert.That(along).IsEqualTo(0d).Within(1e-12);
        await Assert.That(DrawingCentreLineGeometry.TryGetAlongDisplacement(from, end, new(-.6, -.8), out along)).IsTrue();
        await Assert.That(along).IsEqualTo(-1d).Within(1e-12);

        await Assert.That(DrawingCentreLineGeometry.TryMoveAlongStroke(from, end, 10, out var moved)).IsTrue();
        await Assert.That(moved.DistanceTo(new(10, 13))).IsLessThan(1e-12);
        await Assert.That(DrawingCentreLineGeometry.TryMoveAlongStroke(from, end, -5, out moved)).IsTrue();
        await Assert.That(moved.DistanceTo(from)).IsLessThan(1e-12);

        await Assert.That(DrawingCentreLineGeometry.TryGetAlongDisplacement(from, from, new(1, 0), out _)).IsFalse();
        await Assert.That(DrawingCentreLineGeometry.TryMoveAlongStroke(from, from, 1, out _)).IsFalse();
        await Assert.That(DrawingCentreLineGeometry.TryGetAlongDisplacement(default, new(1e-9, 0), new(1, 0), out _)).IsFalse();
        await Assert.That(DrawingCentreLineGeometry.TryMoveAlongStroke(default, new(1e-9, 0), 1, out _)).IsFalse();

        foreach (var bad in new[] { double.NaN, double.PositiveInfinity, double.NegativeInfinity })
        {
            await Assert.That(DrawingCentreLineGeometry.TryGetAlongDisplacement(from, end, new(bad, 0), out _)).IsFalse();
            await Assert.That(DrawingCentreLineGeometry.TryGetAlongDisplacement(new(bad, 0), end, default, out _)).IsFalse();
            await Assert.That(DrawingCentreLineGeometry.TryMoveAlongStroke(from, end, bad, out _)).IsFalse();
            await Assert.That(DrawingCentreLineGeometry.TryMoveAlongStroke(from, new(0, bad), 1, out _)).IsFalse();
        }
    }
}
