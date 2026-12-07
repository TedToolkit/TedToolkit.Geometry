namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class EdgeSagQueriesTests
{
    [Test]
    [Arguments("trimmed-line")]
    [Arguments("line-endpoint")]
    [Arguments("full-circle")]
    [Arguments("trimmed-circle")]
    [Arguments("rational")]
    public async Task Should_match_pinned_record_edge_samples_and_distance(string name)
    {
        var observations = await SolidCoreReference.ReadObservations("edge_sag_queries", "TEDTOOLKIT_EDGE_SAG_REFERENCE");
        var native = observations[name];
        var line = new LineSegment3d(new(0, 1, 0), new(6, 1, 0));
        var circle = new Circle3d(Frame3d.Identity, 2);
        var rational = new BSplineCurve(2, [new(0, -1, 0), new(2, 3, 1), new(4, 0, 1)], [2, 2, 2, 5, 5, 5], [1, .4, 1]);
        (ICurve3d Curve, ParameterInterval Interval, double Sag, Point3d Probe) scenario = name switch
        {
            "trimmed-line" => (line, new(.2, .8), 0, new(3, 1, 2)),
            "line-endpoint" => (line, new(.2, .8), .2, new(6, 1, 0)),
            "full-circle" => (circle, new(0, Math.Tau), .1, new(3, 0, 4)),
            "trimmed-circle" => (circle, new(.2, 1.5), .005, new(2, 3, 0)),
            "rational" => (rational, new(2.4, 4.7), .025, new(1.5, 1.2, 2)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var body = MakeWire(scenario.Curve, scenario.Interval);
        var samples = body.SampleEdgeBySag(new(0), scenario.Sag);
        await Assert.That(samples.Length).IsEqualTo((int)native[0]);
        await Assert.That(samples[0].Parameter).IsEqualTo(scenario.Interval.Min);
        await Assert.That(samples[^1].Parameter).IsEqualTo(scenario.Interval.Max);
        for (var i = 0; i < samples.Length; i++)
        {
            var start = 2 + 4 * i;
            var expected = new Point3d(native[start + 1], native[start + 2], native[start + 3]);
            await Assert.That(Math.Abs(samples[i].Parameter - native[start])).IsLessThan(1e-13);
            await Assert.That(samples[i].Point.OffsetFrom(expected).Length).IsLessThan(1e-12);
            if (i > 0)
                await Assert.That(samples[i].Parameter).IsGreaterThan(samples[i - 1].Parameter);
        }
        var distance = body.EstimateDistanceToEdge(new(0), scenario.Probe, scenario.Sag);
        await Assert.That(Math.Abs(distance - native[1])).IsLessThan(1e-10);
        await Assert.That(distance <= samples.Min(sample => sample.Point.OffsetFrom(scenario.Probe).Length)).IsTrue();
    }

    [Test]
    public async Task Should_reject_nonfinite_queries_and_hold_a_point_interval()
    {
        var body = MakeWire(new Circle3d(Frame3d.Identity, 2), new(.5, .5));
        var samples = body.SampleEdgeBySag(new(0), 0);
        await Assert.That(samples.Length).IsEqualTo(2);
        await Assert.That(samples[0]).IsEqualTo(samples[1]);
        await Assert.That(body.EstimateDistanceToEdge(new(0), default, 0)).IsEqualTo(2).Within(1e-14);
        await Assert.That(() => body.SampleEdgeBySag(new(0), double.NaN)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => body.EstimateDistanceToEdge(new(0), new(double.PositiveInfinity, 0, 0), 1))
            .Throws<ArgumentOutOfRangeException>();
    }

    private static Brep MakeWire(ICurve3d curve, ParameterInterval interval) => BrepTestTopology.NewBody(
        [new(curve.Evaluate(interval.Min)), new(curve.Evaluate(interval.Max))],
        [new(curve, interval, new(0), new(1))], [], [],
        [BrepTestTopology.NewShell(new(0), [], [new(0)])], [BrepTestTopology.NewRegion(true, [new(0)], true)]);
}
