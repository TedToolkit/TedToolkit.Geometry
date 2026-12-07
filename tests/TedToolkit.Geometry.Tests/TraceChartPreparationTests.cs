namespace TedToolkit.Geometry.Tests;

internal sealed class TraceChartPreparationTests
{
    private static readonly Bounds2d Chart = new(0, 0, 2, 3);
    private static readonly ParameterInterval GuideDomain = new(0, 4);
    private static readonly RoundSectionWitness[] Witnesses =
    [
        new(new(new(2, 0, 0), new(2, 1.5), new(1, 3)), new(-1, 0, 0)),
        new(new(new(.25, 0, 0), new(-.25, .5), new(2.4, 0)), new(-1, 0, 0)),
        new(new(new(1, 0, 0), new(0, 3), new(.25, 3)), new(1, 0, 0)),
    ];

    [Test]
    [Arguments("closed-retries", true)]
    [Arguments("open-retries", false)]
    public async Task Should_match_the_native_attempt_order_and_share_failed_attempt_updates(string name, bool closed)
    {
        var plan = MakePlan(closed);
        var snapshots = new List<RoundSectionWitness[]>();
        var success = ExactRoundBuilder.TryTraceRoundThroughStations(plan, Witnesses, new(Chart, SurfaceSeamDirections.Both),
            new(Chart, SurfaceSeamDirections.V), Attempt, out var result);
        await Assert.That(success).IsFalse();
        await Assert.That(result).IsNull();
        var native = (await ReadNative())[name];
        await Assert.That(snapshots.Count).IsEqualTo((int)native[0]);
        var offset = 1;
        foreach (var attempt in snapshots)
        foreach (var witness in attempt)
        {
            var sample = witness.Sample;
            await Assert.That(sample.Point.X).IsEqualTo(native[offset++]);
            await Assert.That(sample.FirstParameters.X).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(sample.FirstParameters.Y).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(sample.SecondParameters.X).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(sample.SecondParameters.Y).IsEqualTo(native[offset++]).Within(1e-12);
        }
        await Assert.That(offset).IsEqualTo(native.Length);

        bool Attempt(Span<RoundSectionWitness> stations)
        {
            snapshots.Add(stations.ToArray());
            if (snapshots.Count == 1)
            {
                var sample = stations[1].Sample;
                stations[1] = stations[1] with { Sample = sample with { SecondParameters = sample.SecondParameters with { X = .9 } } };
            }
            return false;
        }
    }

    [Test]
    public async Task Should_stop_at_the_first_success_and_keep_both_closed_chart_lifts()
    {
        var line = new Line3d(default, new(1, 0, 0));
        var planFound = ExactRoundBuilder.TryPlanRoundRailStations(line, GuideDomain, false,
            [new(default, true, true), new(new(1, 0, 0), false, true)], out var plan);
        await Assert.That(planFound).IsTrue();
        var closed = MakeSmallPatch("closed-patch");
        var plane = new PlanarSurface3d(default, new(1, 0, 0), new(0, 1, 0)).CreatePatch(new(0, 0, 2, 1));
        RoundSectionWitness[] ends =
        [
            new(new(default, default, default), new(1, 0, 0)),
            new(new(new(1, 0, 0), new(1, 0), new(1, 0)), new(1, 0, 0)),
        ];
        var calls = 0;
        var success = ExactRoundBuilder.TryTraceRoundThroughStations(plan!, ends,
            new(new(0, 0, 2, 1), SurfaceSeamDirections.U), new(new(0, 0, 2, 1), SurfaceSeamDirections.None),
            Attempt, out var traced);
        await Assert.That(success).IsTrue();
        await Assert.That(calls).IsEqualTo(2);
        await Assert.That(traced![0].Sample.FirstParameters.X).IsEqualTo(2);
        await Assert.That(ends[0].Sample.FirstParameters.X).IsEqualTo(0);
        foreach (var station in traced)
        {
            var sample = station.Sample;
            await Assert.That(closed.Evaluate(sample.FirstParameters.X, sample.FirstParameters.Y).OffsetFrom(sample.Point).Length).IsLessThan(1e-12);
            await Assert.That(plane.Evaluate(sample.SecondParameters.X, sample.SecondParameters.Y).OffsetFrom(sample.Point).Length).IsLessThan(1e-12);
        }

        bool Attempt(Span<RoundSectionWitness> stations)
        {
            calls++;
            return stations[0].Sample.FirstParameters.X == 2;
        }
    }

    [Test]
    [Arguments("multi-patch", SurfaceBoundarySides.None)]
    [Arguments("clipped-patch", SurfaceBoundarySides.None)]
    [Arguments("closed-patch", SurfaceBoundarySides.None)]
    [Arguments("weight-mismatch", SurfaceBoundarySides.None)]
    [Arguments("pole-patch", SurfaceBoundarySides.MinimumU)]
    public async Task Should_preserve_native_bezier_cells_and_boundary_classification(string name, SurfaceBoundarySides collapsed)
    {
        var spline = name is "multi-patch" or "clipped-patch" ? MakeMultiPatch() : MakeSmallPatch(name);
        Bounds2d? clip = name == "clipped-patch" ? new(.2, -.5, .8, 1) : null;
        var patch = SurfaceIntersections.PrepareSplineIntersectionPatch(spline, clip);
        var native = (await ReadNative())[name];
        var cells = patch.Pieces.ToArray();
        await Assert.That(cells.Length).IsEqualTo((int)native[0]);
        await Assert.That((patch.ClosedDirections & SurfaceSeamDirections.U) != 0).IsEqualTo(native[1] == 1);
        await Assert.That((patch.ClosedDirections & SurfaceSeamDirections.V) != 0).IsEqualTo(native[2] == 1);
        await Assert.That(patch.CollapsedSides != SurfaceBoundarySides.None).IsEqualTo(native[3] == 1);
        await Assert.That(patch.CollapsedSides).IsEqualTo(collapsed);
        if (clip is { } bounds)
            await Assert.That(patch.Surface.ActiveSurfaceBounds).IsEqualTo(bounds);

        var offset = 4;
        foreach (var cell in cells)
        {
            var p = cell.Surface;
            await Assert.That(p.DomainU.Start).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(p.DomainU.End).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(p.DomainV.Start).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(p.DomainV.End).IsEqualTo(native[offset++]).Within(1e-12);
            await Assert.That(cell.ContinuesAfterU).IsEqualTo(native[offset++] == 1);
            await Assert.That(cell.ContinuesAfterV).IsEqualTo(native[offset++] == 1);
            foreach (var (s, t) in new[] { (0d, 0d), (.31, .72), (1d, 1d) })
            {
                var u = double.Lerp(p.DomainU.Start, p.DomainU.End, s);
                var v = double.Lerp(p.DomainV.Start, p.DomainV.End, t);
                var point = p.Evaluate(u, v);
                await Assert.That(point.OffsetFrom(new(native[offset], native[offset + 1], native[offset + 2])).Length).IsLessThan(2e-12);
                await Assert.That(point.OffsetFrom(spline.Evaluate(u, v)).Length).IsLessThan(2e-12);
                offset += 3;
            }
            var weightScale = p.Weights[0] / native[offset + 3];
            for (var i = 0; i < p.ControlPoints.Length; i++)
            {
                var point = new Point3d(native[offset], native[offset + 1], native[offset + 2]);
                await Assert.That(p.ControlPoints[i].OffsetFrom(point).Length).IsLessThan(2e-12);
                await Assert.That(p.Weights[i] / weightScale).IsEqualTo(native[offset + 3]).Within(2e-12);
                offset += 4;
            }
        }
        await Assert.That(offset).IsEqualTo(native.Length);
    }

    private static RoundRailStationPlan MakePlan(bool closed)
    {
        var line = new Line3d(default, new(1, 0, 0));
        ICurve3d guide = closed ? new BSplineCurve(1,
            [default, new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), default], [0, 0, 1, 2, 3, 4, 4]) : line;
        RoundRailEnd[] ends = [new(new(2, 0, 0), false, true, line), new(new(.25, 0, 0), false, false, line), new(new(1, 0, 0), true, true, line)];
        return ExactRoundBuilder.TryPlanRoundRailStations(guide, GuideDomain, closed, ends, out var plan)
            ? plan : throw new InvalidOperationException("The test guide did not produce its rail station plan.");
    }

    private static BSplineSurface MakeMultiPatch()
    {
        double[] x = [0, .25, .62, 1];
        double[] y = [-1, 0, 2];
        var points = new Point3d[x.Length * y.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < x.Length; i++)
        for (var j = 0; j < y.Length; j++)
        {
            var k = i * y.Length + j;
            points[k] = new(x[i], y[j], .1 * (i * i) + .12 * j);
            weights[k] = 1 + .1 * (i + j);
        }
        return new(2, 1, points, [0, 0, 0, .55, 1, 1, 1], [-1, -1, 0, 2, 2], weights);
    }

    private static BSplineSurface MakeSmallPatch(string name) => new(1, 1,
        [default, name == "pole-patch" ? default : new(0, 1, 0), new(1, 0, 0), new(1, 1, .3), default, new(0, 1, 0)],
        [0, 0, 1, 2, 2], [0, 0, 1, 1], [1, 2, .8, 1.1, name == "closed-patch" ? 1 : 1.2, 2]);

    private static Task<IReadOnlyDictionary<string, double[]>> ReadNative() =>
        SolidCoreReference.ReadObservations("trace_chart_preparation", "TEDTOOLKIT_TRACE_CHART_PREPARATION_REFERENCE");
}
