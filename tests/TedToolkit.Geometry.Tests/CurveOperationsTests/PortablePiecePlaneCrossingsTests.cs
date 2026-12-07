// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts piece_plane_crossings regressions in solidcore-ops/src/curve.rs.

using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests;

internal sealed class PortablePiecePlaneCrossingsTests
{
    private const double ZoneTolerance = 1e-5;
    private static readonly FrameRecord Xz = new(default, new(1, 0, 0), new(0, 0, -1));

    /// <summary>Keeps the shared endpoint once before the later piece's distinct crossing.</summary>
    [Test]
    public async Task Should_keep_a_shared_endpoint_once_in_piece_order()
    {
        var a = new SegmentRecord(new(-1, -1, 0), default);
        var b = new SegmentRecord(default, new(1, 1, 0));
        var c = CrossingSegment(2);

        var hits = CurveOperations.FindPiecePlaneCrossings([(a, 0, 1), (b, 0, 1), (c, 0, 1)], Xz);

        await Assert.That(hits.SequenceEqual([default, new(2, 0)])).IsTrue();
    }

    /// <summary>Suppresses hits below and at the zone boundary and keeps hits above it.</summary>
    [Test]
    [Arguments(.5, 1)]
    [Arguments(1d, 1)]
    [Arguments(1.5, 2)]
    public async Task Should_apply_the_inclusive_kernel_zone_tolerance(double factor, int expectedCount)
    {
        var a = new SegmentRecord(new(-1, -1, 0), default);
        var b = new SegmentRecord(default, new(1, 1, 0));
        var offset = factor * ZoneTolerance;

        var hits = CurveOperations.FindPiecePlaneCrossings([(a, 0, 1), (b, 0, 1), (CrossingSegment(offset), 0, 1)], Xz);

        await Assert.That(hits.Length).IsEqualTo(expectedCount);
        await Assert.That(hits[0]).IsEqualTo(default(Coordinate2));
        if (expectedCount == 2)
            await Assert.That(hits[1]).IsEqualTo(new Coordinate2(offset, 0));
    }

    /// <summary>Preserves curve order and compares both projected coordinates only against retained hits.</summary>
    [Test]
    public async Task Should_keep_hits_outside_each_retained_points_disk()
    {
        var polyline = new PolylineRecord([new(10, -2, 0), new(6, 2, 0), new(2, -2, 0)]);
        var coplanar = new SegmentRecord(new(-9, 0, 2), new(-10, 0, 3));
        var step = .75 * ZoneTolerance;

        var hits = CurveOperations.FindPiecePlaneCrossings([
            (polyline, 0, 2), (CrossingSegment(0), 0, 1), (coplanar, 0, 1),
            (CrossingSegment(step), 0, 1), (CrossingSegment(2 * step), 0, 1), (CrossingSegment(step, step), 0, 1),
        ], Xz);

        await Assert.That(hits.SequenceEqual([new(8, 0), new(4, 0), default, new(2 * step, 0), new(step, step)])).IsTrue();
    }

    /// <summary>Returns an empty result for no pieces even when the supplied plane frame is malformed.</summary>
    [Test]
    public async Task Should_skip_plane_validation_when_the_piece_list_is_empty()
    {
        await Assert.That(CurveOperations.FindPiecePlaneCrossings([], Xz)).IsEmpty();
        await Assert.That(CurveOperations.FindPiecePlaneCrossings([], default)).IsEmpty();

        Action nonempty = () => CurveOperations.FindPiecePlaneCrossings([(CrossingSegment(0), 0, 1)], default);
        await Assert.That(nonempty).Throws<ArgumentException>();
    }

    /// <summary>Reports a later invalid interval even after the first piece has produced a hit.</summary>
    [Test]
    public async Task Should_throw_without_returning_earlier_hits_when_a_later_piece_is_invalid()
    {
        var valid = CrossingSegment(0);
        var later = CrossingSegment(2);
        await Assert.That(CurveOperations.FindPiecePlaneCrossings([(valid, 0, 1)], Xz).Length).IsEqualTo(1);

        Action query = () => CurveOperations.FindPiecePlaneCrossings([(valid, 0, 1), (later, 1, 0)], Xz);
        await Assert.That(query).Throws<ArgumentOutOfRangeException>();
    }

    private static SegmentRecord CrossingSegment(double x, double v = 0) => new(new(x, -1, -v), new(x, 1, -v));
}
