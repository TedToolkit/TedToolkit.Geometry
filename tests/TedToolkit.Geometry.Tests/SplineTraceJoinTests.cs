namespace TedToolkit.Geometry.Tests;

internal sealed class SplineTraceJoinTests
{
    [Test]
    [Arguments("scrambled")]
    [Arguments("twins")]
    [Arguments("unfold")]
    [Arguments("closed-unfolded")]
    [Arguments("closed-joined")]
    [Arguments("junction")]
    [Arguments("neighboring-buckets")]
    public async Task Should_match_the_pinned_oriented_arc_assembly(string name)
    {
        var expected = (await SolidCoreReference.ReadObservations("spline_trace_join", "TEDTOOLKIT_SPLINE_TRACE_JOIN_SOLIDCORE_REFERENCE"))[name];
        var arcs = ArcPoints(name).Select((points, patch) => (ReadOnlyMemory<SurfaceIntersectionTracePoint>)points.Select(p =>
            new SurfaceIntersectionTracePoint(new(p, new(p.X + patch, p.Y), new(p.Z, p.X - patch)), patch, patch + 10)).ToArray()).ToArray();
        var curves = SurfaceIntersections.JoinSplineIntersectionArcs(arcs, name == "junction" ? [default] : [], 1e-8, 1e-3);
        await Assert.That(curves.Length).IsEqualTo((int)expected[0]);
        var col = 1;
        foreach (var curve in curves)
        {
            await Assert.That(curve.IsClosed).IsEqualTo(expected[col++] == 1);
            var points = curve.Points.ToArray();
            await Assert.That(points.Length).IsEqualTo((int)expected[col++]);
            foreach (var p in points)
            {
                var sample = p.Sample;
                await Assert.That(sample.Point.OffsetFrom(new(expected[col], expected[col + 1], expected[col + 2])).Length)
                    .IsLessThanOrEqualTo(2e-14);
                await Assert.That(p.FirstPatch).IsEqualTo((int)expected[col + 3]);
                await Assert.That(sample.FirstParameters.X).IsEqualTo(expected[col + 4]).Within(2e-14);
                await Assert.That(sample.FirstParameters.Y).IsEqualTo(expected[col + 5]).Within(2e-14);
                await Assert.That(p.SecondPatch).IsEqualTo((int)expected[col + 6]);
                await Assert.That(sample.SecondParameters.X).IsEqualTo(expected[col + 7]).Within(2e-14);
                await Assert.That(sample.SecondParameters.Y).IsEqualTo(expected[col + 8]).Within(2e-14);
                col += 9;
            }
        }
        await Assert.That(col).IsEqualTo(expected.Length);
    }

    [Test]
    public async Task Should_validate_arc_witnesses_and_respect_cancellation()
    {
        var invalid = new ReadOnlyMemory<SurfaceIntersectionTracePoint>[] { new SurfaceIntersectionTracePoint[] { new(default, -1, 0) } };
        await Assert.That(() => SurfaceIntersections.JoinSplineIntersectionArcs(invalid, [], 1e-8, 1e-4)).Throws<ArgumentException>();
        using var cancelled = new CancellationTokenSource();
        cancelled.Cancel();
        await Assert.That(() => SurfaceIntersections.JoinSplineIntersectionArcs([], [], 1e-8, 1e-4, cancelled.Token))
            .Throws<OperationCanceledException>();
    }

    private static Point3d[][] ArcPoints(string name) => name switch
    {
        "scrambled" => [[new(1, 0, 0), new(1.5, 0, 0), new(2, 0, 0)], [new(2, 0, 0), new(2.5, 0, 0), new(3, 0, 0)],
            [default, new(.5, 0, 0), new(1, 0, 0)]],
        "twins" => [[new(-1, 0, 0), new(0, 1, 0), new(1, 0, 0)], [new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0)],
            [new(-1, 0, 0), new(0, -1, 0), new(1, 0, 0)]],
        "unfold" => [FoldedParabola()],
        "closed-unfolded" => [Enumerable.Range(0, 41).Select(i =>
        {
            var (sin, cos) = Math.SinCos(Math.Tau * i / 40);
            return new Point3d(cos, sin, 0);
        }).ToArray()],
        "closed-joined" => [[new(1, 0, 0), new(0, 1, 0), new(-1, 0, 0)], [new(-1, 0, 0), new(0, -1, 0), new(1, 0, 0)]],
        "junction" => [[default, new(.2, 0, 0), new(1, 0, 0)], [new(0, 1, 0), new(0, .2, 0), default],
            [default, new(-.2, 0, 0), new(-1, 0, 0)], [default, new(0, -.2, 0), new(0, -1, 0)], [default, new(0, 0, .0001)]],
        "neighboring-buckets" => [[new(-1, 0, 0), new(-1e-9, 0, 0)], [new(1e-9, 0, 0), new(1, 0, 0)],
            [new(1.0001, 0, 0), new(2, 0, 0)]],
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static Point3d[] FoldedParabola()
    {
        var half = Enumerable.Range(0, 21).Select(i =>
        {
            var x = i / 20d;
            return new Point3d(x, x * x, 0);
        }).ToArray();
        return [.. half, .. half.Reverse().Skip(1)];
    }
}
