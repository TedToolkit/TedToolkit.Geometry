using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;
using TedToolkit.Geometry.Record;

namespace TedToolkit.Geometry.Tests.BrepTests;

internal sealed class BadGapRepairTests
{
    /// <summary>Covers the lifted native cube edge by growing only its own and its two endpoints' zones.</summary>
    [Test]
    public async Task Should_cover_the_native_lifted_cube_edge_without_moving_geometry()
    {
        // solidcore-ops/tests/heal.rs::repair_bad_gaps_covers_lifted_edge_to_zero_failures.
        const double gap = .0003;
        var (source, edgeId) = CreateLiftedEdgeBox(10, 1e-5, gap);
        var before = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(before.CheckToleranceGaps().Passes).IsFalse();

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);
        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Repaired);
        await Assert.That(report.Kept).IsTrue();
        await Assert.That(report.Edge).IsEqualTo(edgeId);
        await Assert.That(report.Vertex).IsNull();
        await Assert.That(report.MovedDistance).IsNull();
        await Assert.That(report.CertifiedGap!.Value).IsGreaterThanOrEqualTo(gap);
        await Assert.That(report.CertifiedGap.Value).IsLessThan(gap + 1e-9);

        var edge = result.Edges[edgeId.Index];
        var ends = new[] { edge.StartVertex!.Value, edge.EndVertex!.Value };
        await Assert.That(edge.Tolerance).IsGreaterThan(report.CertifiedGap.Value);
        foreach (var end in ends)
            await Assert.That(result.Vertices[end].Tolerance).IsGreaterThanOrEqualTo(2 * gap);
        await Assert.That(result.Tolerance).IsEqualTo(source.Tolerance);
        await Assert.That(result with { Edges = source.Edges, Vertices = source.Vertices }).IsEqualTo(source);
        for (var i = 0; i < source.Edges.Length; i++)
            await Assert.That(result.Edges[i] with { Tolerance = source.Edges[i].Tolerance }).IsEqualTo(source.Edges[i]);
        for (var i = 0; i < source.Vertices.Length; i++)
            await Assert.That(result.Vertices[i] with { Tolerance = source.Vertices[i].Tolerance }).IsEqualTo(source.Vertices[i]);
        await Assert.That(result.Edges.Where((_, i) => i != edgeId.Index).SequenceEqual(source.Edges.Where((_, i) => i != edgeId.Index))).IsTrue();
        await Assert.That(result.Vertices.Where((_, i) => !ends.Contains(i)).SequenceEqual(source.Vertices.Where((_, i) => !ends.Contains(i)))).IsTrue();
        await Assert.That(source.Edges[edgeId.Index].Tolerance).IsEqualTo(1e-5);
        await Assert.That(ends.All(i => source.Vertices[i].Tolerance == 1e-5)).IsTrue();

        result.ValidateTopology(requireMatchingTrimParameters: true);
        var healed = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(healed.CheckToleranceGaps().Passes).IsTrue();
        await Assert.That(healed.GetVolume(1e-8)).IsEqualTo(before.GetVolume(1e-8)).Within(1e-3);
    }

    /// <summary>Recenters the native displaced box corner and changes only its stored position.</summary>
    [Test]
    public async Task Should_recenter_the_native_displaced_box_corner_without_growing_zones()
    {
        // First part of solidcore-ops/tests/heal.rs::repair_bad_gaps_recenters_displaced_vertex_and_covers_spread_ends.
        const double displacement = .015;
        var (source, vertex) = CreateDisplacedVertexBox(displacement);
        var before = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(before.CheckBrep(BrepValidationLevel.Full).IsValid).IsFalse();

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Repaired);
        await Assert.That(report.Kept).IsTrue();
        await Assert.That(report.Vertex).IsEqualTo(vertex);
        await Assert.That(report.Edge).IsNull();
        await Assert.That(report.CertifiedGap).IsNull();
        await Assert.That(report.MovedDistance!.Value).IsEqualTo(displacement).Within(1e-12);
        var original = source.Vertices[vertex.Index];
        await Assert.That(original.Point).IsEqualTo(new Coordinate3(displacement, 0, 0));
        var expected = source with { Vertices = source.Vertices.SetItem(vertex.Index, original with { Point = default }) };
        await Assert.That(result.Vertices.SequenceEqual(expected.Vertices)).IsTrue();
        await Assert.That(result with { Vertices = source.Vertices }).IsEqualTo(source);

        result.ValidateTopology(requireMatchingTrimParameters: true);
        var after = BrepConverter.ToKernel(result, validateTopology: true);
        await Assert.That(after.CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
        await Assert.That(after.GetVolume(1e-8)).IsEqualTo(1000d).Within(1e-6);
    }

    /// <summary>Returns the original record when the vertex move exceeds the caller's cap.</summary>
    [Test]
    public async Task Should_refuse_a_vertex_move_beyond_the_caller_limit()
    {
        var (source, vertex) = CreateDisplacedVertexBox(.015);

        var (result, report) = BrepOperations.RepairBadGaps(source, .01);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.ExceedsMaximumGap);
        await Assert.That(report.Vertex).IsEqualTo(vertex);
        await Assert.That(report.MovedDistance).IsNull();
        await Assert.That(ReferenceEquals(source, result)).IsTrue();
    }

    /// <summary>Refuses a midpoint that cannot cover the spread of incident ends in the existing vertex zone.</summary>
    [Test]
    public async Task Should_refuse_spread_incident_ends_without_growing_the_vertex_zone()
    {
        const double offset = .0000075;
        var (stock, vertex) = CreateDisplacedVertexBox(.015);
        var incident = Enumerable.Range(0, stock.Edges.Length).Where(i =>
            stock.Edges[i].StartVertex == vertex.Index || stock.Edges[i].EndVertex == vertex.Index).ToArray();
        var source = stock with
        {
            Edges = stock.Edges.SetItem(incident[0], ShiftEnd(stock.Edges[incident[0]], offset))
                .SetItem(incident[1], ShiftEnd(stock.Edges[incident[1]], -offset)),
        };

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Uncertified);
        await Assert.That(report.Vertex).IsEqualTo(vertex);
        await Assert.That(report.Edge).IsNull();
        await Assert.That(report.MovedDistance).IsNull();
        await Assert.That(ReferenceEquals(source, result)).IsTrue();

        EdgeRecord ShiftEnd(EdgeRecord edge, double x)
        {
            var curve = (SegmentRecord)edge.Curve;
            return edge with
            {
                Curve = edge.StartVertex == vertex.Index
                    ? curve with { Start = curve.Start with { X = x } }
                    : curve with { End = curve.End with { X = x } },
            };
        }
    }

    /// <summary>Covers the pinned spread endpoints by growing only their anchored vertex once the edge is covered.</summary>
    [Test]
    public async Task Should_cover_spread_ends_at_the_anchored_corner_without_moving_it()
    {
        const double gap = .0002;
        var (source, vertex, edge) = CreateNativeSpreadEndsBox(10, coverEdge: true);
        var before = BrepConverter.ToKernel(source, validateTopology: true);
        var uncovered = before.CheckToleranceGaps().Issues.ToArray();
        await Assert.That(uncovered.Length).IsGreaterThan(0);
        await Assert.That(uncovered.All(issue => issue.Vertex == vertex)).IsTrue();

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Repaired);
        await Assert.That(report.Vertex).IsEqualTo(vertex);
        await Assert.That(report.Edge).IsNull();
        await Assert.That(report.MovedDistance).IsNull();
        await Assert.That(report.CertifiedGap!.Value).IsGreaterThanOrEqualTo(gap);
        await Assert.That(report.CertifiedGap.Value).IsLessThan(gap + 1e-9);
        var repaired = result.Vertices[vertex.Index];
        await Assert.That(repaired.Tolerance).IsGreaterThan(2 * report.CertifiedGap.Value);
        await Assert.That(repaired.Tolerance).IsLessThan(2 * gap + 1e-9);
        await Assert.That(repaired.Tolerance).IsGreaterThan(result.Edges[edge.Index].Tolerance);
        await Assert.That(result.Vertices.SetItem(vertex.Index, repaired with { Tolerance = source.Vertices[vertex.Index].Tolerance })
            .SequenceEqual(source.Vertices)).IsTrue();
        await Assert.That(result with { Vertices = source.Vertices }).IsEqualTo(source);

        result.ValidateTopology(requireMatchingTrimParameters: true);
        await Assert.That(BrepConverter.ToKernel(result, validateTopology: true).CheckBrep(BrepValidationLevel.Full).IsValid).IsTrue();
    }

    /// <summary>Routes the original pinned edge tolerance through the existing edge repair.</summary>
    [Test]
    public async Task Should_keep_the_edge_repair_for_the_uncovered_native_spread_end()
    {
        var (source, vertex, edge) = CreateNativeSpreadEndsBox(10, coverEdge: false);

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Repaired);
        await Assert.That(report.Edge).IsEqualTo(edge);
        await Assert.That(report.Vertex).IsNull();
        await Assert.That(result.Edges[edge.Index].Tolerance).IsGreaterThan(.0002);
        await Assert.That(result.Vertices[vertex.Index].Tolerance).IsGreaterThan(.0002);
        await Assert.That(result.Vertices[vertex.Index].Point).IsEqualTo(source.Vertices[vertex.Index].Point);
    }

    /// <summary>Refuses the anchored vertex growth when the proved endpoint gap exceeds the caller's cap.</summary>
    [Test]
    public async Task Should_refuse_spread_end_growth_beyond_the_caller_limit()
    {
        var (source, vertex, _) = CreateNativeSpreadEndsBox(10, coverEdge: true);

        var (result, report) = BrepOperations.RepairBadGaps(source, .00015);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.ExceedsMaximumGap);
        await Assert.That(report.Vertex).IsEqualTo(vertex);
        await Assert.That(report.CertifiedGap!.Value).IsGreaterThan(.00015);
        await Assert.That(ReferenceEquals(result, source)).IsTrue();
    }

    /// <summary>Applies the cap at the anchored vertex when its endpoint midpoint has a larger worst gap.</summary>
    [Test]
    public async Task Should_cover_spread_ends_when_only_the_discarded_midpoint_exceeds_the_cap()
    {
        const double maximumGap = .000205;
        const double edgeZone = .00021;
        var apex = new Point3d(0, 0, 10);
        Point3d[] rim = [new(10, 0, 0), new(0, 10, 0), new(-9.9, 1.4, 0), new(-6, -8, 0), new(8, -6, 0)];
        var section = rim.Select((point, i) => new LineSegment3d(point, rim[(i + 1) % rim.Length])).ToArray();
        var stock = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateLoftToPoint(section, apex));
        var apexPoint = new Coordinate3(apex.X, apex.Y, apex.Z);
        var vertex = Enumerable.Range(0, stock.Vertices.Length).Single(i => stock.Vertices[i].Point == apexPoint);
        var movedEnds = new Dictionary<Coordinate3, Coordinate3>
        {
            [new(10, 0, 0)] = new(.0002, 0, apex.Z),
            [new(0, 10, 0)] = new(0, .0002, apex.Z),
            [new(-9.9, 1.4, 0)] = new(-.000198, .000028, apex.Z),
        };
        var vertices = stock.Vertices.Select(item => item with { Tolerance = 1e-5 }).ToArray();
        var edges = stock.Edges.Select(item => item with { Tolerance = 1e-5 }).ToArray();
        var edited = 0;
        for (var i = 0; i < edges.Length; i++)
        {
            var edge = edges[i];
            var atStart = edge.StartVertex == vertex;
            if (!atStart && edge.EndVertex != vertex)
                continue;
            var other = (atStart ? edge.EndVertex : edge.StartVertex)!.Value;
            if (!movedEnds.TryGetValue(vertices[other].Point, out var movedEnd))
                continue;
            var segment = (SegmentRecord)edge.Curve;
            edges[i] = edge with
            {
                Curve = atStart ? segment with { Start = movedEnd } : segment with { End = movedEnd },
                Tolerance = edgeZone,
            };
            vertices[other] = vertices[other] with { Tolerance = edgeZone };
            edited++;
        }
        await Assert.That(edited).IsEqualTo(3);
        await Assert.That(double.Hypot(.000199, .0001)).IsGreaterThan(maximumGap);
        var source = stock with { Tolerance = 1e-5, Vertices = [.. vertices], Edges = [.. edges] };

        var (result, report) = BrepOperations.RepairBadGaps(source, maximumGap);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Repaired);
        await Assert.That(report.Vertex).IsEqualTo(new BrepVertexId(vertex));
        await Assert.That(report.Edge).IsNull();
        await Assert.That(report.MovedDistance).IsNull();
        await Assert.That(report.CertifiedGap!.Value).IsLessThan(maximumGap);
        await Assert.That(result.Vertices[vertex].Point).IsEqualTo(apexPoint);
        await Assert.That(result.Vertices[vertex].Tolerance).IsGreaterThan(.0004);
    }

    /// <summary>Protects the opposite wall of a thin solid from the proposed vertex ball.</summary>
    [Test]
    public async Task Should_refuse_a_spread_end_ball_reaching_the_opposite_wall()
    {
        var (source, vertex, _) = CreateNativeSpreadEndsBox(.00025, coverEdge: true);
        var stock = BrepConverter.ToKernel(source, validateTopology: true);
        await Assert.That(stock.GetVertexClearance(vertex).Status).IsEqualTo(BrepClearanceStatus.Clear);

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.VertexClearance);
        await Assert.That(report.Vertex).IsEqualTo(vertex);
        await Assert.That(report.CertifiedGap!.Value).IsGreaterThan(.000125);
        await Assert.That(ReferenceEquals(result, source)).IsTrue();
    }

    /// <summary>Replays the native caller-limit, body-ratio and opposite-wall refusals.</summary>
    [Test]
    [Arguments(10d, .001, .35, BrepBadGapRepairStatus.ExceedsMaximumGap)]
    [Arguments(10d, 1e-6, .002, BrepBadGapRepairStatus.ExceedsRatioLimit)]
    [Arguments(.001, 1e-5, .0006, BrepBadGapRepairStatus.EdgeClearance)]
    public async Task Should_refuse_without_growing_any_zones(double height, double zone, double lift,
        BrepBadGapRepairStatus expected)
    {
        // solidcore-ops/tests/heal.rs::repair_bad_gaps_refuses_excessive_short_edge_or_reaching_gaps.
        var (source, edge) = CreateLiftedEdgeBox(height, zone, lift);
        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(expected);
        await Assert.That(report.Kept).IsFalse();
        await Assert.That(report.Edge).IsEqualTo(edge);
        await Assert.That(ReferenceEquals(result, source)).IsTrue();
        await Assert.That(result.Edges[edge.Index].Tolerance).IsEqualTo(zone);
    }

    /// <summary>Preserves the native body-zone floor when the original edge and vertex zones were explicitly smaller.</summary>
    [Test]
    public async Task Should_floor_all_grown_zones_at_the_body_tolerance()
    {
        const double bodyZone = .001;
        var (fixture, edgeId) = CreateLiftedEdgeBox(10, 1e-5, .0003);
        var source = fixture with { Tolerance = bodyZone };

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Repaired);
        await Assert.That(report.CertifiedGap!.Value).IsLessThan(bodyZone);
        var edge = result.Edges[edgeId.Index];
        await Assert.That(edge.Tolerance).IsEqualTo(bodyZone);
        await Assert.That(result.Vertices[edge.StartVertex!.Value].Tolerance).IsEqualTo(bodyZone);
        await Assert.That(result.Vertices[edge.EndVertex!.Value].Tolerance).IsEqualTo(bodyZone);
    }

    /// <summary>Refuses a face obstacle whose authored zone the current clearance query cannot honor.</summary>
    [Test]
    public async Task Should_refuse_the_larger_authored_zone_on_an_opposite_face()
    {
        var (stock, _) = CreateLiftedEdgeBox(.002, 1e-5, .0003);
        var (ordinary, baseline) = BrepOperations.RepairBadGaps(stock, .2);
        await Assert.That(baseline.Status).IsEqualTo(BrepBadGapRepairStatus.Repaired);
        await Assert.That(ReferenceEquals(stock, ordinary)).IsFalse();

        // The stock box adds the upper plane as face 1. Its authored zone spans the .0017 gap.
        var source = stock with { Faces = stock.Faces.SetItem(1, stock.Faces[1] with { Tolerance = .002 }) };
        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.UnsupportedFaceTolerance);
        await Assert.That(ReferenceEquals(result, source)).IsTrue();
    }

    /// <summary>Refuses a zone that fits the spatial edge length and would invalidate a lift's length.</summary>
    [Test]
    public async Task Should_refuse_if_growing_the_edge_zone_adds_a_trim_failure()
    {
        var (stock, edgeId) = CreateLiftedEdgeBox(10, 1e-5, .0003, width: .001);
        var edge = stock.Edges[edgeId.Index];
        var segment = (SegmentRecord)edge.Curve;
        var extension = Math.CopySign(.0003, segment.End.Y - segment.Start.Y);
        var source = stock with
        {
            Edges = stock.Edges.SetItem(edgeId.Index, edge with
            {
                Curve = new SegmentRecord(segment.Start with { Y = segment.Start.Y - extension },
                    segment.End with { Y = segment.End.Y + extension }),
            }),
            Loops = [.. stock.Loops.Select(loop => loop with
            {
                Trims = [.. loop.Trims.Select(trim => trim.Edge == edgeId.Index ? Shorten(trim) : trim)],
            })],
        };

        var before = BrepConverter.ToKernel(source);
        var hypothetical = BrepConverter.ToKernel(source with
        {
            Edges = source.Edges.SetItem(edgeId.Index, source.Edges[edgeId.Index] with { Tolerance = .0007 }),
        });
        foreach (var use in before.GetRadialEdgeUses(edgeId).ToArray())
        {
            await Assert.That((before.CheckEdgeTrim(use).Issues & BrepEdgeTrimIssues.ShorterThanTolerance) != 0).IsFalse();
            await Assert.That((hypothetical.CheckEdgeTrim(use).Issues & BrepEdgeTrimIssues.ShorterThanTolerance) != 0).IsTrue();
        }

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);
        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Validation);
        await Assert.That(report.CertifiedGap!.Value).IsGreaterThan(.0004);
        await Assert.That(report.CertifiedGap.Value).IsLessThan(.0016);
        await Assert.That(ReferenceEquals(result, source)).IsTrue();

        static TrimRecord Shorten(TrimRecord trim)
        {
            var uv = (SegmentRecord)trim.ParameterCurve;
            return trim with
            {
                ParameterCurve = new SegmentRecord(At(.3), At(.7)),
            };

            Coordinate3 At(double fraction) => new(double.Lerp(uv.Start.X, uv.End.X, fraction),
                double.Lerp(uv.Start.Y, uv.End.Y, fraction), 0);
        }
    }

    /// <summary>Keeps the input identity for a clean box.</summary>
    [Test]
    public async Task Should_retain_the_original_record_when_its_gaps_are_covered()
    {
        var (source, _) = CreateLiftedEdgeBox(10, 1e-5, 0);
        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Unchanged);
        await Assert.That(report.Edge).IsNull();
        await Assert.That(report.Vertex).IsNull();
        await Assert.That(report.MovedDistance).IsNull();
        await Assert.That(ReferenceEquals(result, source)).IsTrue();
    }

    /// <summary>Requires a spatial edge-to-face defect before using the paired UV gap as a growth bound.</summary>
    [Test]
    public async Task Should_not_enlarge_a_tolerance_for_a_displaced_pcurve_on_its_support_plane()
    {
        var (stock, edge) = CreateLiftedEdgeBox(10, 1e-5, 0);
        var bottomLoop = stock.Faces[0].Loops[0];
        var loop = stock.Loops[bottomLoop];
        var index = Enumerable.Range(0, loop.Trims.Length).Single(i => loop.Trims[i].Edge == edge.Index);
        var trim = loop.Trims[index];
        var segment = (SegmentRecord)trim.ParameterCurve;
        var displaced = new SegmentRecord(segment.Start with { Y = .001 }, segment.End with { Y = .001 });
        var source = stock with
        {
            Loops = stock.Loops.SetItem(bottomLoop, loop with
            {
                Trims = loop.Trims.SetItem(index, trim with { ParameterCurve = displaced }),
            }),
        };

        var (result, report) = BrepOperations.RepairBadGaps(source, .2);

        await Assert.That(report.Status).IsEqualTo(BrepBadGapRepairStatus.Uncertified);
        await Assert.That(report.Edge).IsEqualTo(edge);
        await Assert.That(ReferenceEquals(result, source)).IsTrue();
    }

    /// <summary>Stops a canceled repair before returning an edited snapshot.</summary>
    [Test]
    public async Task Should_stop_on_cancellation()
    {
        var (source, edge) = CreateLiftedEdgeBox(10, 1e-5, .0003);
        using var cancellation = new CancellationTokenSource();
        cancellation.Cancel();

        await Assert.That(() => BrepOperations.RepairBadGaps(source, .2, cancellation.Token))
            .Throws<OperationCanceledException>();
        await Assert.That(source.Edges[edge.Index].Tolerance).IsEqualTo(1e-5);
    }

    private static (BrepRecord Body, BrepVertexId Vertex) CreateDisplacedVertexBox(double displacement)
    {
        var (stock, _) = CreateLiftedEdgeBox(10, 1e-5, 0);
        var id = Enumerable.Range(0, stock.Vertices.Length).Single(i => stock.Vertices[i].Point == default);
        var vertex = stock.Vertices[id] with { Point = new(displacement, 0, 0), MassAttribute = new MassAttributeRecord(2, .125) };
        return (stock with { Vertices = stock.Vertices.SetItem(id, vertex) }, new(id));
    }

    private static (BrepRecord Body, BrepVertexId Vertex, BrepEdgeId Edge) CreateNativeSpreadEndsBox(double height, bool coverEdge)
    {
        // The second half of solidcore-ops/tests/heal.rs::repair_bad_gaps_recenters_displaced_vertex_and_covers_spread_ends
        // moves the (0,0,0) end of the first bottom edge, which runs along Y, by +.0002 in X alone.
        var (stock, edgeId) = CreateLiftedEdgeBox(height, 1e-5, 0);
        var edge = stock.Edges[edgeId.Index];
        var segment = (SegmentRecord)edge.Curve;
        var atStart = segment.Start == default;
        var vertex = (atStart ? edge.StartVertex : edge.EndVertex)!.Value;
        var other = (atStart ? edge.EndVertex : edge.StartVertex)!.Value;
        const double edgeZone = .00021;
        var result = stock with
        {
            Edges = stock.Edges.SetItem(edgeId.Index, edge with
            {
                Curve = atStart ? segment with { Start = segment.Start with { X = .0002 } }
                    : segment with { End = segment.End with { X = .0002 } },
                Tolerance = coverEdge ? edgeZone : edge.Tolerance,
            }),
            Vertices = coverEdge ? stock.Vertices.SetItem(other, stock.Vertices[other] with { Tolerance = edgeZone }) : stock.Vertices,
        };
        return (result, new(vertex), edgeId);
    }

    private static (BrepRecord Body, BrepEdgeId Edge) CreateLiftedEdgeBox(double height, double zone, double lift, double width = 10)
    {
        var stock = BrepConverter.ToRecordWithRadialUses(BrepPrimitives.CreateBox(Frame3d.Identity, 10, width, height));
        var edge = Enumerable.Range(0, stock.Edges.Length).Single(i =>
        {
            var curve = (SegmentRecord)stock.Edges[i].Curve;
            return curve.Start == default && curve.End == new Coordinate3(0, width, 0) ||
                   curve.End == default && curve.Start == new Coordinate3(0, width, 0);
        });
        var edges = stock.Edges.Select((item, i) =>
        {
            if (i != edge)
                return item with { Tolerance = zone };
            var original = (SegmentRecord)item.Curve;
            return item with
            {
                Tolerance = zone,
                Curve = new SegmentRecord(original.Start with { Z = lift }, original.End with { Z = lift }),
            };
        });
        return (stock with
        {
            Tolerance = zone,
            Vertices = [.. stock.Vertices.Select(vertex => vertex with { Tolerance = zone })],
            Edges = [.. edges],
        }, new(edge));
    }
}
