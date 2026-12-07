namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("boundary-cluster-prefers-tangent")]
    [Arguments("boundary-cluster-prefers-smaller-gap")]
    [Arguments("boundary-cluster-keeps-earlier")]
    [Arguments("boundary-cluster-skips-other-side")]
    [Arguments("boundary-cluster-keeps-crossing")]
    [Arguments("boundary-cluster-skips-distant")]
    [Arguments("boundary-cluster-checks-between")]
    public async Task Should_match_pinned_boundary_start_ranking_and_cluster_refusal(string name)
    {
        var native = (await ReadObservations())[name];
        var between = name == "boundary-cluster-checks-between";
        var first = BoundaryPlane(between ? (u, v) => new(.2 + .005 * u, v, 0) : (u, v) => new(u, v, 0));
        var second = between ? new BSplineSurface(2, 1, [new(.2, 0, 0), new(.2, 1, 0),
            new(.2025, 0, 12e-6), new(.2025, 1, 12e-6), new(.205, 0, 0), new(.205, 1, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]) : BoundaryPlane((u, v) => new(u, v, 0));
        var u0 = between ? 0 : .25;
        var u1 = between ? 1 : name == "boundary-cluster-skips-distant" ? .35 : .254;
        var v1 = name == "boundary-cluster-skips-other-side" ? .02 : 0;
        var kind0 = name switch
        {
            "boundary-cluster-prefers-tangent" => SplineBoundaryStartKind.Coincidence,
            "boundary-cluster-keeps-crossing" => SplineBoundaryStartKind.Crossing,
            _ => SplineBoundaryStartKind.TangentCurve,
        };
        var earlier = name == "boundary-cluster-keeps-earlier";
        var d0 = kind0 == SplineBoundaryStartKind.Coincidence ? 0 : earlier ? 2e-7 : 8e-7;
        var d1 = earlier || kind0 == SplineBoundaryStartKind.Coincidence ? 8e-7 : 2e-7;
        var a = new SurfaceIntersectionSample(first.Evaluate(u0, 0), new(u0, 0), new(u0, 0));
        var b = new SurfaceIntersectionSample(first.Evaluate(u1, 0), new(u1, 0), new(u1, v1));

        var result = SurfaceIntersections.ClusterSplineBoundaryStarts(first, Full, second, Full,
            [new(a, kind0, d0), new(b, SplineBoundaryStartKind.TangentCurve, d1)], Tolerance);

        await Assert.That(result.Length).IsEqualTo((int)native[0]);
        var actual = result.OrderBy(start => start.Sample.FirstParameters.X).ToArray();
        for (var i = 0; i < actual.Length; i++)
            await Assert.That(actual[i].Sample.FirstParameters.X).IsEqualTo(native[i + 1]).Within(1e-12);
    }

    [Test]
    public async Task Should_keep_both_folded_boundary_visits_at_the_same_spatial_start()
    {
        var native = (await ReadObservations())["boundary-folded-starts"];
        var folded = FoldedBoundaryForStarts();
        var wall = BoundaryPlane((u, v) => new(.25, 3 * u - 1, 2 * v - 1));

        var hit = SurfaceIntersections.FindSplineBoundaryIntersections(folded, Full, wall, Full);

        await Assert.That(hit.StartPoints.Length).IsEqualTo(4);
        await Assert.That(hit.TouchingPoints.Length + hit.Curves.Length).IsEqualTo(0);
        var starts = hit.StartPoints.ToArray();
        for (var i = 3; i < native.Length; i += 7)
        {
            var reference = BoundaryWitness(native, i);
            await Assert.That(starts.Any(sample => sample.Point.OffsetFrom(reference.Point).Length <= Tolerance &&
                sample.FirstParameters.DistanceTo(reference.FirstParameters) <= Tolerance &&
                sample.SecondParameters.DistanceTo(reference.SecondParameters) <= Tolerance)).IsTrue();
        }
        var onEdge = starts.Where(sample => sample.FirstParameters.Y == 0).OrderBy(sample => sample.FirstParameters.X).ToArray();
        await Assert.That(onEdge.Length).IsEqualTo(2);
        await Assert.That(onEdge[0].Point.OffsetFrom(onEdge[1].Point).Length).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(onEdge[0].FirstParameters.X).IsEqualTo(.25).Within(1e-10);
        await Assert.That(onEdge[1].FirstParameters.X).IsEqualTo(.75).Within(1e-10);
    }

    [Test]
    public async Task Should_restore_both_paired_corner_contacts_after_global_tracing()
    {
        var folded = FoldedBoundaryForStarts();
        var wall = BoundaryPlane((u, v) => new(.25 + u * (1 + .2 * v), -u * (1 + .4 * v), 2 * v - 1));

        var hit = SurfaceIntersections.IntersectSplines(folded, Full, wall, Full);

        await Assert.That(hit.Curves.Length + hit.Junctions.Length + hit.Overlaps.Length).IsEqualTo(0);
        var paired = hit.Points.ToArray().OrderBy(point => point.FirstParameters.X).ToArray();
        await Assert.That(paired.Length).IsEqualTo(2);
        await Assert.That(paired[0].FirstParameters.X).IsEqualTo(.25).Within(1e-8);
        await Assert.That(paired[1].FirstParameters.X).IsEqualTo(.75).Within(1e-8);
        foreach (var sample in paired)
        {
            await Assert.That(sample.Point.OffsetFrom(new(.25, 0, 0)).Length).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(sample.SecondParameters.DistanceTo(new(0, .5))).IsLessThanOrEqualTo(1e-8);
        }
    }

    private static BSplineSurface FoldedBoundaryForStarts() => new(2, 1,
        [new(1, 0, 0), new(1, 1, -.2), new(-1, 0, 0), new(-1, 1, 0), new(1, 0, 0), new(1, 1, .2)],
        [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
}
