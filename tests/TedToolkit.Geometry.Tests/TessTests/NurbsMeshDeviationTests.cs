using TedToolkit.Geometry.Tess;

namespace TedToolkit.Geometry.Tests.TessTests;

internal sealed class NurbsMeshDeviationTests
{
    [Test]
    [Arguments(0, .2, .7)]
    [Arguments(1, .55, .31)]
    [Arguments(2, .9, .12)]
    public async Task Should_recover_a_surface_point_from_a_nearby_seed(int id, double u, double v)
    {
        var surface = NurbsMeshGridTests.BumpyPatch();
        var target = surface.Evaluate(u, v);
        var expected = (await ReadSolidCore())[$"nurbs-foot-{id}"];
        var seed = surface.GetNearestControlPointSeed(target);
        var found = surface.TryProjectNear(target, new(u + .03, v - .03), 1e-9, out var foot);
        await Assert.That(found).IsTrue();
        await Assert.That(foot.Parameters.DistanceTo(new(expected[0], expected[1]))).IsLessThan(1e-11);
        await Assert.That(seed.DistanceTo(new(expected[2], expected[3]))).IsLessThan(1e-11);
        await Assert.That(foot.Parameters.DistanceTo(new(u, v))).IsLessThan(1e-11);
    }

    [Test]
    public async Task Should_recompute_the_free_parameter_when_the_other_hits_the_domain_edge()
    {
        var skew = new BSplineSurface(1, 1, [new(0, 0, 0), new(1, 1, 0), new(1, 0, 0), new(2, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1]);
        var target = new Point3d(.3, .9, .2);
        var foot = skew.FindFootNear(target, new(.5, .5));
        var expected = (await ReadSolidCore())["nurbs-foot-side"];
        await Assert.That(foot.Parameters.X).IsEqualTo(expected[0]).Within(1e-12);
        await Assert.That(foot.Parameters.Y).IsEqualTo(expected[1]).Within(1e-12);
        await Assert.That(foot.Parameters.Y).IsEqualTo(.6).Within(1e-12);
        await Assert.That(foot.Distance).IsEqualTo(expected[2]).Within(1e-12);
        await Assert.That(skew.TryProjectNear(target, new(.5, .5), .05, out _)).IsFalse();
    }

    [Test]
    public async Task Should_measure_mean_worst_and_over_tolerance_from_an_independent_triangle_mesh()
    {
        var surface = NurbsTrimmedMeshTests.Plane();
        var vertices = new[] { .02, .08 }.SelectMany(height => new[]
        {
            new NurbsTrimVertex(new(.1, .1), new(1, 1, height)),
            new NurbsTrimVertex(new(.8, .1), new(8, 1, height)),
            new NurbsTrimVertex(new(.1, .8), new(1, 8, height)),
        });
        var mesh = new TrimmedNurbsMesh([.. vertices], [new(0, 1, 2), new(3, 4, 5)]);
        var deviation = NurbsMeshDeviation.Measure(surface, mesh, .04);
        var expected = (await ReadSolidCore())["nurbs-deviation-lifted"];
        await Assert.That(deviation.Maximum).IsEqualTo(expected[0]).Within(1e-12);
        await Assert.That(deviation.MeanTriangleMaximum).IsEqualTo(expected[1]).Within(1e-12);
        await Assert.That(deviation.TrianglesOverTolerance).IsEqualTo((int)expected[2]);
        await Assert.That(deviation.TriangleCount).IsEqualTo((int)expected[3]);
        await Assert.That(deviation.WorstTriangle).IsEqualTo((int)expected[4]);
        await Assert.That(NurbsMeshDeviation.Measure(surface, new([], []), 0).WorstTriangle).IsNull();
        var malformed = mesh with { Triangles = [new(0, 1, 6)] };
        await Assert.That(() => NurbsMeshDeviation.Measure(surface, malformed, .04)).Throws<ArgumentException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> ReadSolidCore() =>
        SolidCoreReference.ReadObservations("geometric_queries", "TEDTOOLKIT_GEOMETRIC_QUERIES_REFERENCE");
}
