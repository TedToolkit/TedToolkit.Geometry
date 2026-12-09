// SPDX-FileCopyrightText: Copyright (c) 2026 The solidcore contributors
// SPDX-License-Identifier: Apache-2.0
// Adapts the collapsed-polyline case in solidcore-record/src/brep/tests.rs.

using System.Collections.Immutable;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepRecordTests;

internal sealed class ValidateStructureTests
{
    /// <summary>Refuses a collapsed polyline segment when the portable B-rep uses it as an edge.</summary>
    [Test]
    public async Task Should_refuse_a_collapsed_polyline_segment_on_a_brep_edge()
    {
        var good = new PolylineRecord([default, new(.5, 0, 0), new(1, 0, 0)]);
        Square(good, 2).ValidateTopology(requireMatchingTrimParameters: true);
        var collapsed = good with { Points = good.Points.SetItem(1, good.Points[0]) };
        var record = Square(collapsed, 2);
        Action validateStructure = record.ValidateStructure;
        Action validateTopology = () => record.ValidateTopology(requireMatchingTrimParameters: true);

        await Assert.That(validateStructure).Throws<ArgumentException>().WithMessageMatching("*collapsed polyline segment*");
        await Assert.That(validateTopology).Throws<ArgumentException>().WithMessageMatching("*collapsed polyline segment*");
    }

    /// <summary>Keeps repeated samples in standalone curves and intersection trace leaders.</summary>
    [Test]
    public void Should_accept_repeated_samples_in_a_standalone_curve_and_an_intersection_leader()
    {
        var leader = new PolylineRecord([default, default, new(1, 0, 0)]);
        leader.ValidateStructure();

        var xy = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0));
        var xz = new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 0, 1));
        var trace = new SurfaceIntersectionCurveRecord(xy, xz, leader, 1e-6);
        trace.ValidateStructure();
        Square(trace, 2).ValidateTopology(requireMatchingTrimParameters: true);
    }

    /// <summary>Checks adjacent coordinate equality without a spatial-distance allowance.</summary>
    [Test]
    public void Should_accept_distinct_neighbors_and_a_nonneighboring_repeat()
    {
        Coordinate3 end = new(1, 0, 0);
        Square(new PolylineRecord([default, new(double.Epsilon, 0, 0), end]), 2)
            .ValidateTopology(requireMatchingTrimParameters: true);
        Square(new PolylineRecord([default, new(.5, 0, 0), default, end]), 3)
            .ValidateTopology(requireMatchingTrimParameters: true);
    }

    private static BrepRecord Square(CurveRecord first, double endParameter)
    {
        Coordinate3[] corners = [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0)];
        var edges = ImmutableArray.CreateBuilder<EdgeRecord>(4);
        var trims = ImmutableArray.CreateBuilder<TrimRecord>(4);
        for (var i = 0; i < 4; i++)
        {
            var j = (i + 1) % 4;
            var start = corners[i];
            var end = corners[j];
            var last = i == 0 ? endParameter : 1;
            edges.Add(new(i == 0 ? first : new SegmentRecord(start, end), 0, last, i, j, false, null) { Tolerance = 1e-6 });
            trims.Add(new(i, null, false, new SplineCurve2dRecord(1, [new(start.X, start.Y), new(end.X, end.Y)],
                [0, 0, last, last])));
        }

        var face = FaceRecord.FromPlane(new PlaneSurfaceRecord(default, new(1, 0, 0), new(0, 1, 0)), new(0, 0, 1, 1), [0]);
        return new(BrepRecord.CurrentVersion, [.. corners.Select(point => new VertexRecord(point, null) { Tolerance = 1e-6 })],
            edges.MoveToImmutable(), [new(trims.MoveToImmutable())], [face], [new([new(0, false)], [])],
            [new(true, false, [new(0, false)])])
        {
            Tolerance = 1e-6,
        };
    }
}
