namespace TedToolkit.Geometry.Tests;

internal sealed class SplitIntersectingEdgesTests
{
    /// <summary>Compares transverse crossings, one-edge cuts at a tee, and a pair with an existing common end.</summary>
    [Test]
    [Arguments("crossing", -1d, false)]
    [Arguments("tee", 0d, false)]
    [Arguments("shared-end", 0d, true)]
    public async Task Should_match_the_native_uses_at_the_intersection(string name, double bottom, bool sharedEnd)
    {
        var topology = new ProtoTopologyManager(.01, 1e-5);
        var x = sharedEnd ? 2 : 1;
        var start = topology.AddVertex(default, 1e-5);
        var end = topology.AddVertex(new(2, 0, 0), 1e-5);
        var otherStart = sharedEnd ? end : topology.AddVertex(new(x, bottom, 0), 1e-5);
        var otherEnd = topology.AddVertex(new(x, 1, 0), 1e-5);
        var a = topology.AddEdge(new(new Line3d(new(-3, 0, 0), new(1, 0, 0)), new(3, 5), start, end) { Tolerance = 1e-5 });
        var b = topology.AddEdge(new(new LineSegment3d(new(x, bottom, 0), new(x, 1, 0)), new(0, 1), otherStart, otherEnd)
        {
            Tolerance = 1e-5,
        });

        var added = topology.SplitIntersectingEdges(a, b);

        var row = (await CurvatureSampleReference.Read())[$"proto-edge-split-{name}"];
        var meeting = topology.GetEdge(a).End!.Value;
        var position = topology.GetVertex(meeting).Position;
        await Assert.That(added?.AddedEdges).IsEqualTo((int)row[0]);
        await Assert.That(position.X).IsEqualTo(row[1]).Within(1e-12);
        await Assert.That(position.Y).IsEqualTo(row[2]).Within(1e-12);
        await Assert.That(topology.GetIncidentEdges(meeting).Length).IsEqualTo((int)row[3]);
        if (!sharedEnd)
            await Assert.That(topology.GetEdge(a).Interval).IsEqualTo(new ParameterInterval(3, 4));
    }

    /// <summary>Checks that a second crossing can cut the upper part created by an earlier crossing.</summary>
    [Test]
    public async Task Should_split_again_in_a_child_interval()
    {
        var topology = new ProtoTopologyManager(.01, 1e-6);
        var curve = new BSplineCurve(2, [new(0, 1, 0), new(1, -2, 0), new(2, 1, 0)], [2, 2, 2, 6, 6, 6]);
        var a = topology.AddVertex(curve.Evaluate(curve.DomainStart), 1e-6);
        var b = topology.AddVertex(curve.Evaluate(curve.DomainEnd), 1e-6);
        var c = topology.AddVertex(default, 1e-6);
        var d = topology.AddVertex(new(2, 0, 0), 1e-6);
        var first = topology.AddEdge(new(curve, new(2, 6), a, b));
        var second = topology.AddEdge(new(new LineSegment3d(default, new(2, 0, 0)), new(0, 1), c, d));

        var added = topology.SplitIntersectingEdges(first, second);

        await Assert.That(added?.AddedEdges).IsEqualTo(4);
        await Assert.That(topology.VertexIds.Length).IsEqualTo(6);
        foreach (var vertex in topology.VertexIds[4..].ToArray())
            await Assert.That(topology.GetIncidentEdges(vertex).Length).IsEqualTo(4);
    }

    /// <summary>Compares the isolated shared interval, endpoint uses, direction, and short-overlap refusal.</summary>
    [Test]
    [Arguments("forward", 6d, 16d)]
    [Arguments("reverse", 16d, 6d)]
    [Arguments("contained", 3d, 7d)]
    [Arguments("whole", 0d, 10d)]
    [Arguments("short", 9.99995, 20d)]
    public async Task Should_combine_only_the_proved_overlap(string name, double from, double to)
    {
        var topology = new ProtoTopologyManager(.01, 1e-5);
        var first = AddLine(topology, 0, 10);
        var second = AddLine(topology, from, to);
        var beforeFirst = topology.GetEdge(first);
        var beforeSecond = topology.GetEdge(second);

        var result = topology.SplitIntersectingEdges(first, second);

        var row = (await CurvatureSampleReference.Read())[$"proto-edge-overlap-{name}"];
        await Assert.That(result.HasValue).IsEqualTo(row[0] == 1);
        var combinedEdges = result?.CombinedEdges.ToArray() ?? [];
        await Assert.That(combinedEdges.Length).IsEqualTo((int)row[1]);
        var activeEdges = topology.VertexIds.ToArray().SelectMany(vertex => topology.GetIncidentEdges(vertex).ToArray()).Distinct();
        await Assert.That(activeEdges.Count()).IsEqualTo((int)row[2]);
        await Assert.That(topology.VertexIds.Length).IsEqualTo((int)row[3]);
        if (combinedEdges.Length == 0)
        {
            await Assert.That(topology.GetEdge(first)).IsEqualTo(beforeFirst);
            await Assert.That(topology.GetEdge(second)).IsEqualTo(beforeSecond);
            return;
        }
        var edge = topology.GetEdge(combinedEdges[0]);
        var start = edge.Start!.Value;
        var end = edge.End!.Value;
        await Assert.That(topology.GetVertex(start).Position.X).IsEqualTo(row[4]).Within(1e-11);
        await Assert.That(topology.GetVertex(end).Position.X).IsEqualTo(row[5]).Within(1e-11);
        await Assert.That(topology.GetIncidentEdges(start).Length + topology.GetIncidentEdges(end).Length).IsEqualTo((int)row[6]);
        await Assert.That(edge.OtherCurves.Length).IsEqualTo(1);
        var definition = edge.OtherCurves.Span[0];
        await Assert.That(definition.IsReversed).IsEqualTo(to < from);
        var (t0, t1) = definition.IsReversed ? (definition.Interval.Max, definition.Interval.Min)
            : (definition.Interval.Min, definition.Interval.Max);
        await Assert.That(definition.Curve.Evaluate(t0).X).IsEqualTo(row[4]).Within(1e-11);
        await Assert.That(definition.Curve.Evaluate(t1).X).IsEqualTo(row[5]).Within(1e-11);
    }

    /// <summary>Checks that refusing the second cut also leaves the first cut unapplied.</summary>
    [Test]
    public async Task Should_leave_both_edges_whole_when_the_second_cut_cannot_be_made()
    {
        var topology = new ProtoTopologyManager(.01, 1e-5);
        var first = AddLine(topology, 0, 10, .001);
        var second = AddLine(topology, 4, 4.005);
        var beforeFirst = topology.GetEdge(first);
        var beforeSecond = topology.GetEdge(second);

        var result = topology.SplitIntersectingEdges(first, second);

        await Assert.That(result.HasValue).IsFalse();
        await Assert.That(topology.GetEdge(first)).IsEqualTo(beforeFirst);
        await Assert.That(topology.GetEdge(second)).IsEqualTo(beforeSecond);
        await Assert.That(topology.VertexIds.Length).IsEqualTo(4);
    }

    /// <summary>Uses the native global intersections to verify both charts and the graph of all resulting pieces.</summary>
    [Test]
    [Arguments("disjoint")]
    [Arguments("disjoint-reversed")]
    [Arguments("mixed")]
    [Arguments("adjacent")]
    [Arguments("crosses-overlap")]
    public async Task Should_split_all_native_overlap_ranges_and_crossings(string name)
    {
        var topology = new ProtoTopologyManager(.01, 1e-5);
        var first = AddLine(topology, 0, 10);
        var points = ReadPolyline(name);
        var polyline = new Polyline3d(points);
        ICurve3d curve = name == "adjacent" ? polyline : polyline.ToBSplineCurve();
        var start = topology.AddVertex(points[0], 1e-5);
        var end = topology.AddVertex(points[^1], 1e-5);
        var second = topology.AddEdge(new(curve, new(curve.DomainStart, curve.DomainEnd), start, end));
        var row = (await CurvatureSampleReference.Read())[$"proto-edge-contacts-{name}"];
        var overlapCount = (int)row[0];
        var crossings = row.AsSpan(2 + 3 * overlapCount).ToArray();
        var innerCrossings = 0;
        var expected = new List<(double Start, double End, bool Reversed)>();
        for (var i = 0; i < overlapCount; i++)
        {
            var left = row[2 + i * 3];
            var right = row[3 + i * 3];
            var reversed = row[4 + i * 3] == 1;
            foreach (var crossing in crossings)
            {
                if (!(left < crossing && crossing < right))
                    continue;
                innerCrossings++;
                expected.Add((left, crossing, reversed));
                left = crossing;
            }
            expected.Add((left, right, reversed));
        }

        var result = topology.SplitIntersectingEdges(first, second);

        await Assert.That(result.HasValue).IsTrue();
        var resolution = result!.Value;
        await Assert.That(resolution.AddedEdges).IsEqualTo(4 * overlapCount + 2 * crossings.Length + innerCrossings);
        await Assert.That(topology.VertexIds.Length).IsEqualTo(4 + 2 * overlapCount + crossings.Length);
        await Assert.That(resolution.CombinedEdges.Length).IsEqualTo(expected.Count);
        for (var i = 0; i < expected.Count; i++)
        {
            var edge = topology.GetEdge(resolution.CombinedEdges.Span[i]);
            var (left, right, reversed) = expected[i];
            await Assert.That(topology.GetVertex(edge.Start!.Value).Position.X).IsEqualTo(left).Within(1e-10);
            await Assert.That(topology.GetVertex(edge.End!.Value).Position.X).IsEqualTo(right).Within(1e-10);
            await Assert.That(edge.OtherCurves.Length).IsEqualTo(1);
            var definition = edge.OtherCurves.Span[0];
            await Assert.That(definition.IsReversed).IsEqualTo(reversed);
            await Assert.That(definition.Curve.Evaluate(reversed ? definition.Interval.Max : definition.Interval.Min).X)
                .IsEqualTo(left).Within(1e-10);
            await Assert.That(definition.Curve.Evaluate(reversed ? definition.Interval.Min : definition.Interval.Max).X)
                .IsEqualTo(right).Within(1e-10);
        }
        foreach (var crossing in crossings)
        {
            var vertex = topology.VertexIds.ToArray().Single(id =>
                topology.GetVertex(id).Position.OffsetFrom(new(crossing, 0, 0)).Length < 1e-10);
            await Assert.That(topology.GetIncidentEdges(vertex).Length).IsEqualTo(4);
        }
    }

    /// <summary>Verifies that an unresolvable later span leaves earlier overlaps and their endpoint uses untouched.</summary>
    [Test]
    public async Task Should_leave_the_pair_whole_if_a_later_overlap_has_no_valid_piece()
    {
        var topology = new ProtoTopologyManager(.01, 1e-5);
        var first = AddLine(topology, 0, 10);
        Point3d[] points = [new(1, 1, 0), new(2, 0, 0), new(3, 0, 0), new(4, 1, 0),
            new(6, 1, 0), new(7, 0, 0), new(7.00005, 0, 0), new(9, 1, 0)];
        var curve = new Polyline3d(points);
        var start = topology.AddVertex(points[0], 1e-5);
        var end = topology.AddVertex(points[^1], 1e-5);
        var second = topology.AddEdge(new(curve, new(0, curve.DomainEnd), start, end));
        var beforeFirst = topology.GetEdge(first);
        var beforeSecond = topology.GetEdge(second);

        var result = topology.SplitIntersectingEdges(first, second);

        await Assert.That(result.HasValue).IsFalse();
        await Assert.That(topology.GetEdge(first)).IsEqualTo(beforeFirst);
        await Assert.That(topology.GetEdge(second)).IsEqualTo(beforeSecond);
        await Assert.That(topology.VertexIds.Length).IsEqualTo(4);
        await Assert.That(topology.GetIncidentEdges(start).SequenceEqual([second])).IsTrue();
        await Assert.That(topology.GetIncidentEdges(end).SequenceEqual([second])).IsTrue();
    }

    /// <summary>Keeps each traversal of a retraced native range and cuts every traversal at a distinct crossing.</summary>
    [Test]
    [Arguments("retraced", false)]
    [Arguments("retraced", true)]
    [Arguments("crosses-retrace", false)]
    [Arguments("crosses-retrace", true)]
    public async Task Should_merge_all_traversals_of_a_shared_range(string name, bool swap)
    {
        var topology = new ProtoTopologyManager(.01, 1e-5);
        var baseline = AddLine(topology, 0, 10);
        var points = ReadPolyline(name);
        var curve = new Polyline3d(points).ToBSplineCurve();
        var start = topology.AddVertex(points[0], 1e-5);
        var end = topology.AddVertex(points[^1], 1e-5);
        var retraced = topology.AddEdge(new(curve, new(curve.DomainStart, curve.DomainEnd), start, end));
        var row = (await CurvatureSampleReference.Read())[$"proto-edge-contacts-{name}"];
        var hasCrossing = row[1] == 1;
        var boundaries = hasCrossing ? new[] { row[2], row[8], row[3] } : new[] { row[2], row[3] };

        var result = topology.SplitIntersectingEdges(swap ? retraced : baseline, swap ? baseline : retraced);

        await Assert.That(row[0]).IsEqualTo(2);
        await Assert.That(row[2]).IsEqualTo(row[5]).Within(1e-12);
        await Assert.That(row[3]).IsEqualTo(row[6]).Within(1e-12);
        await Assert.That(row[4] + row[7]).IsEqualTo(1);
        await Assert.That(result.HasValue).IsTrue();
        var resolution = result!.Value;
        await Assert.That(resolution.AddedEdges).IsEqualTo(hasCrossing ? 9 : 5);
        await Assert.That(topology.VertexIds.Length).IsEqualTo(4 + boundaries.Length);
        await Assert.That(resolution.CombinedEdges.Length).IsEqualTo(boundaries.Length - 1);
        for (var i = 0; i < resolution.CombinedEdges.Length; i++)
        {
            var edge = topology.GetEdge(resolution.CombinedEdges.Span[i]);
            await Assert.That(edge.OtherCurves.Length).IsEqualTo(2);
            await Assert.That(edge.OtherCurves.ToArray().Count(definition => definition.IsReversed)).IsEqualTo(1);
            await Assert.That(topology.GetVertex(edge.Start!.Value).Position.X).IsEqualTo(boundaries[i]).Within(1e-10);
            await Assert.That(topology.GetVertex(edge.End!.Value).Position.X).IsEqualTo(boundaries[i + 1]).Within(1e-10);
            foreach (var definition in edge.OtherCurves.ToArray())
            {
                var startParameter = definition.IsReversed ? definition.Interval.Max : definition.Interval.Min;
                var endParameter = definition.IsReversed ? definition.Interval.Min : definition.Interval.Max;
                await Assert.That(definition.Curve.Evaluate(startParameter).X).IsEqualTo(boundaries[i]).Within(1e-10);
                await Assert.That(definition.Curve.Evaluate(endParameter).X).IsEqualTo(boundaries[i + 1]).Within(1e-10);
            }
        }
        if (hasCrossing)
        {
            var vertex = topology.VertexIds.ToArray().Single(id =>
                topology.GetVertex(id).Position.OffsetFrom(new(boundaries[1], 0, 0)).Length < 1e-10);
            await Assert.That(topology.GetIncidentEdges(vertex).Length).IsEqualTo(4);
        }
    }

    private static Point3d[] ReadPolyline(string name)
    {
        Point3d[] points = name switch
        {
            "mixed" => [new(1, 1, 0), new(2, 0, 0), new(3, 0, 0), new(4, 1, 0), new(6, -1, 0), new(7, -1, 0)],
            "adjacent" => [new(1, 1, 0), new(2, 0, 0), new(3, 0, 0), new(4, 0, 0), new(5, 1, 0)],
            "crosses-overlap" => [new(1, 1, 0), new(2, 0, 0), new(6, 0, 0), new(7, 1, 0), new(4, -1, 0), new(8, -1, 0)],
            "retraced" => [new(2, 1, 0), new(2, 0, 0), new(4, 0, 0), new(2, 0, 0), new(2, -1, 0)],
            "crosses-retrace" => [new(1, 2, 0), new(2, 0, 0), new(6, 0, 0), new(2, 0, 0), new(1, 1, 0), new(7, -1, 0), new(8, -1, 0)],
            _ => [new(1, 1, 0), new(2, 0, 0), new(3, 0, 0), new(4, 1, 0), new(6, 1, 0), new(7, 0, 0), new(8, 0, 0), new(9, 1, 0)],
        };
        if (name == "disjoint-reversed")
            Array.Reverse(points);
        return points;
    }

    private static ProtoEdgeId AddLine(ProtoTopologyManager topology, double from, double to, double definitionTolerance = 1e-5)
    {
        var a = new Point3d(from, 0, 0);
        var b = new Point3d(to, 0, 0);
        var start = topology.AddVertex(a, 1e-5);
        var end = topology.AddVertex(b, 1e-5);
        return topology.AddEdge(new(new LineSegment3d(a, b), new(0, 1), start, end)
        {
            Tolerance = 1e-5, Definition = new(definitionTolerance),
        });
    }
}
