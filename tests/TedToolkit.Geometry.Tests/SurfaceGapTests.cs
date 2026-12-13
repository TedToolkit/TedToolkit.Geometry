using TedToolkit.Geometry.Convert;

namespace TedToolkit.Geometry.Tests;

internal sealed class SurfaceGapTests
{
    private static readonly PlanarSurface3d Plane = new(default, new(1, 0, 0), new(0, 1, 0));
    private static readonly Bounds2d PlaneBounds = new(0, 0, 4, 3);
    private static readonly ParameterInterval PeakInterval = new(14.25, 15.8);

    [Test]
    [Arguments("trimmed-peak")]
    [Arguments("stop-early")]
    [Arguments("boundary")]
    [Arguments("own-surface")]
    public async Task Should_match_curve_to_surface_gap_extrema_and_witnesses(string name)
    {
        var row = (await CurvatureSampleReference.Read())[$"surface-gap-{name}"];
        var flat = Grid([0, 4], [0, 3], (_, _) => 0);
        var trace = new CurveOnSurface(Grid([0, 4], [0, 3], (_, _) => 0),
            new(1, [new(.31, 1.3, 0), new(3.42, 2.1, 0)], [0, 0, 1, 1]));
        ICurve3d source = name switch
        {
            "boundary" => new LineSegment3d(new(-.25, 1, .1), new(-1, 1, .25)),
            "own-surface" => trace,
            _ => Peak(),
        };
        ISurface3d target = name is "boundary" or "own-surface" ? flat : Plane;
        var options = name switch
        {
            "stop-early" => new SurfaceGapOptions(8, DistanceTolerance: 5, StopAbove: 5),
            "boundary" => new SurfaceGapOptions(6),
            "own-surface" => new SurfaceGapOptions(5),
            _ => default,
        };
        var range = name is "boundary" or "own-surface" ? (ParameterInterval?)null : PeakInterval;

        await Assert.That(source.TrySampleSurfaceGaps(target, out var result, range, PlaneBounds, options)).IsTrue();
        await AssertSummary(result, row);
        await AssertWitness(result.Minimum, new(result.Minimum.Parameters, 0), row, 3);
        if (name == "own-surface")
        {
            // At an exact tie the managed result retains the first witness. Native projection can break the tie by roundoff.
            await Assert.That(row[15]).IsLessThan(1e-12);
            await Assert.That(result.Maximum.Target.Distance).IsEqualTo(0d);
            await Assert.That(result.Maximum).IsEqualTo(result.Minimum);
        }
        else
        {
            await AssertWitness(result.Maximum, new(result.Maximum.Parameters, 0), row, 15);
        }
    }

    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_sample_trimmed_knot_spans_in_both_axes_with_u_varying_fastest(bool stop)
    {
        var domain = new Bounds2d(.5, .25, 3.5, 2.75);
        var source = Grid([0, 1, 3, 4], [0, 1, 2, 3], (u, v) => u == 3 && v == 1 ? 8 : u * .1 + v * .01);
        var row = (await CurvatureSampleReference.Read())[stop ? "surface-gap-spline-grid-stop" : "surface-gap-spline-grid"];

        var options = new SurfaceGapOptions(3, 4, DistanceTolerance: stop ? 2 : null, StopAbove: stop ? 2 : null);
        await Assert.That(source.TrySampleSurfaceGaps(domain, Plane, out var result, PlaneBounds, options)).IsTrue();
        await AssertSummary(result, row);
        await AssertWitness(result.Minimum, result.Minimum.Parameters, row, 3);
        await AssertWitness(result.Maximum, result.Maximum.Parameters, row, 15);
    }

    [Test]
    public async Task Should_apply_single_span_sampling_in_both_axes_of_a_plane()
    {
        var row = (await CurvatureSampleReference.Read())["surface-gap-plane-grid"];
        var domain = new Bounds2d(.5, .25, 3.5, 2.75);

        await Assert.That(Plane.TrySampleSurfaceGaps(domain, Plane, out var result, PlaneBounds, new(4, 4))).IsTrue();
        await AssertSummary(result, row);
        await Assert.That(result.Maximum.Target.Distance).IsEqualTo(row[15]).Within(1e-12);
        await Assert.That(result.Maximum.Parameters).IsEqualTo(domain.Min);
    }

    [Test]
    public async Task Should_measure_the_trimmed_edge_against_its_support_without_requiring_a_uv_trim()
    {
        var sheet = BrepPrimitives.CreatePlanarRectangle(Plane, PlaneBounds);
        var edges = sheet.Edges.ToArray();
        edges[0] = edges[0] with { Curve = Peak(), Interval = PeakInterval };
        var trims = sheet.Loops[0].Edges.ToArray();
        trims[0] = trims[0] with { ParameterCurve = null! };
        var body = new Brep(sheet.Vertices.ToArray(), edges, [new(trims)], sheet.Faces.ToArray(),
            sheet.Shells.ToArray(), sheet.Regions.ToArray());
        var reference = await CurvatureSampleReference.Read();
        var use = body.GetRadialEdgeUses(new(0))[0];

        await Assert.That(body.TryGetMaximumEdgeFaceGap(use, out var gap)).IsTrue();
        await Assert.That(body.TryGetMaximumEdgeFaceGapWithRefusal(use, out var detailedGap, out var refusal)).IsTrue();
        await Assert.That(detailedGap).IsEqualTo(gap);
        await Assert.That(refusal).IsNull();
        foreach (var name in new[] { "front", "back" })
        {
            var row = reference[$"edge-face-gap-{name}"];
            await Assert.That(gap.Target.Distance).IsEqualTo(row[0]).Within(1e-12);
            await Assert.That(gap.Parameters).IsEqualTo(row[1]).Within(1e-12);
            await Assert.That(gap.Target.Parameters.DistanceTo(new(row[2], row[3]))).IsLessThan(1e-12);
            await Assert.That(gap.Point.OffsetFrom(new(row[4], row[5], row[6])).Length).IsLessThan(1e-12);
            await Assert.That(gap.Target.Point.OffsetFrom(new(row[7], row[8], row[9])).Length).IsLessThan(1e-12);
        }
        await Assert.That(body.GetLoopTrim(new(new(0), false), new(0), 0).ParameterCurve).IsNull();

        var collapsed = body.Edges.ToArray();
        collapsed[0] = collapsed[0] with { Interval = new(15) };
        var pointEdge = new Brep(body.Vertices.ToArray(), collapsed, body.Loops.ToArray(), body.Faces.ToArray(),
            body.Shells.ToArray(), body.Regions.ToArray());
        await Assert.That(pointEdge.TryGetMaximumEdgeFaceGap(use, out _)).IsFalse();
    }

    [Test]
    public async Task Should_distinguish_a_single_edge_parameter_from_a_positive_interval()
    {
        // topology/edgeuse/p1.rs::gaps_of_loop_edge_uses stores [0.5, 0.5] on a square's edge.
        const double station = .5;
        var sheet = BrepPrimitives.CreatePlanarRectangle(Plane, PlaneBounds);
        var record = BrepConverter.ToRecord(sheet);
        var edge = record.Edges[0];
        var collapsed = BrepConverter.ToKernel(record with
        {
            Edges = record.Edges.SetItem(0, edge with { Start = station, End = station }),
        });
        var use = collapsed.GetRadialEdgeUses(new(0))[0];
        await Assert.That(collapsed.TryGetMaximumEdgeFaceGap(use, out var oldGap)).IsFalse();
        await Assert.That(collapsed.TryGetMaximumEdgeFaceGapWithRefusal(use, out var gap, out var refusal)).IsFalse();
        await Assert.That(gap).IsEqualTo(default(SurfaceGapSample<double>));
        await Assert.That(gap).IsEqualTo(oldGap);
        await Assert.That(refusal?.Parameter).IsEqualTo(station);

        var next = Math.BitIncrement(station);
        var narrow = BrepConverter.ToKernel(record with
        {
            Edges = record.Edges.SetItem(0, edge with { Start = station, End = next }),
        });
        use = narrow.GetRadialEdgeUses(new(0))[0];
        await Assert.That(narrow.TryGetMaximumEdgeFaceGap(use, out oldGap)).IsTrue();
        await Assert.That(narrow.TryGetMaximumEdgeFaceGapWithRefusal(use, out gap, out refusal)).IsTrue();
        await Assert.That(refusal).IsNull();
        await Assert.That(gap).IsEqualTo(oldGap);
        await Assert.That(gap.Parameters == station || gap.Parameters == next).IsTrue();
        await Assert.That(gap.Target.Distance).IsEqualTo(0);
    }

    [Test]
    public async Task Should_reject_invalid_ranges_and_support_cancellation()
    {
        var curve = Peak();
        await Assert.That(() => curve.TrySampleSurfaceGaps(Plane, out _, new(15))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => curve.TrySampleSurfaceGaps(Plane, out _, options: new(-1))).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => curve.TrySampleSurfaceGaps(Plane, out _, cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static BSplineCurve Peak() => new(1, [new(1, 1, 0), new(1, 1, 0), new(1, 1, 0), new(1, 1, 0),
        new(1, 1, 0), new(1, 1, 10), new(1, 1, 0)], [10, 10, 11, 12, 13, 14, 15, 16, 16]);

    private static BSplineSurface Grid(double[] us, double[] vs, Func<double, double, double> height) =>
        new(1, 1, us.SelectMany(u => vs.Select(v => new Point3d(u, v, height(u, v)))).ToArray(),
            [us[0], .. us, us[^1]], [vs[0], .. vs, vs[^1]]);

    private static async Task AssertSummary<T>(SurfaceGapResult<T> result, double[] row)
    {
        await Assert.That(result.SamplesEvaluated).IsEqualTo((int)row[0]);
        await Assert.That(result.AllDropsNormal).IsEqualTo(row[1] == 1);
        await Assert.That(result.ExceededLimit).IsEqualTo(row[2] == 1);
    }

    private static async Task AssertWitness<T>(SurfaceGapSample<T> sample, Point2d parameters, double[] row, int offset)
    {
        await Assert.That(sample.Target.Distance).IsEqualTo(row[offset]).Within(1e-9);
        await Assert.That(parameters.DistanceTo(new(row[offset + 1], row[offset + 2]))).IsLessThan(1e-9);
        await Assert.That(sample.Point.OffsetFrom(new(row[offset + 3], row[offset + 4], row[offset + 5])).Length).IsLessThan(1e-9);
        await Assert.That(sample.Target.Parameters.DistanceTo(new(row[offset + 6], row[offset + 7]))).IsLessThan(1e-8);
        await Assert.That(sample.Target.Point.OffsetFrom(new(row[offset + 8], row[offset + 9], row[offset + 10])).Length).IsLessThan(1e-8);
        await Assert.That(sample.IsBoundaryDrop).IsEqualTo(row[offset + 11] == 2);
    }
}
