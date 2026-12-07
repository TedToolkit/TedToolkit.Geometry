namespace TedToolkit.Geometry.Tests;

internal sealed class PointNeighborSearchTests
{
    [Test]
    [Arguments("point-single-hit", new double[] { 0, 5, .001 }, 0, .01)]
    [Arguments("point-double-hit", new double[] { 0, .001, -.001 }, 0, .01)]
    [Arguments("point-alone", new double[] { 1 }, 0, 1)]
    [Arguments("point-limit", new double[] { .25, .125, 0 }, 1, .125)]
    public async Task Should_match_native_neighbor_selection_and_distance_order(string name, double[] coordinates,
        int index, double tolerance)
    {
        var row = (await Native())[name];
        var points = coordinates.Select(x => new Point3d(x, 0, 0)).ToArray();
        var result = PointMatching.FindNearestNeighbor(points, index, tolerance);
        await Assert.That(result.IsWithinTolerance).IsEqualTo(row[0] == 1);
        await Assert.That(result.NearestIndex).IsEqualTo(coordinates.Length == 1 ? null : (int?)row[1]);
        await Assert.That(result.NearestDistance).IsEqualTo(coordinates.Length == 1 ? double.PositiveInfinity : row[2]);
        await Assert.That(result.SecondNearestDistance).IsEqualTo(coordinates.Length <= 2 ? double.PositiveInfinity : row[3]);
    }

    [Test]
    [Arguments("vertex-empty", new int[] { }, 1)]
    [Arguments("vertex-rejected", new int[] { 0 }, .05)]
    [Arguments("vertex-tolerance", new int[] { 2, 1, 0 }, .05)]
    [Arguments("vertex-coincident-first", new int[] { 0, 3, 4 }, 0)]
    [Arguments("vertex-exact-first", new int[] { 4, 3 }, 0)]
    public async Task Should_match_native_vertex_zone_tolerances_and_the_coincident_shortcut(string name,
        int[] vertexIndices, double tolerance)
    {
        var row = (await Native())[name];
        var candidates = vertexIndices.Select(index => new BrepVertexId(index)).ToArray();
        var body = new Brep([new(new(.1, 0, 0)), new(new(.2, 0, 0)) { Tolerance = .2 },
            new(new(.3, 0, 0)) { Tolerance = .3 }, new(new(5e-13, 0, 0)), new(default(Point3d))],
            [], [], [], [], []);
        var result = body.FindNearbyVertex(default, candidates, tolerance);
        BrepVertexId? expected = row[0] == 1 ? candidates[(int)row[1]] : null;
        await Assert.That(result.Match).IsEqualTo(expected);
        await Assert.That(result.NearestExaminedDistance).IsEqualTo(candidates.Length == 0 ? double.PositiveInfinity : row[2]);
    }

    [Test]
    public async Task Should_keep_finite_distances_when_squaring_would_overflow_or_underflow()
    {
        var result = PointMatching.FindNearestNeighbor([default, new(1e200, 0, 0), new(1e-200, 0, 0)], 0, 1e-199);
        await Assert.That(result.NearestIndex).IsEqualTo((int?)2);
        await Assert.That(result.IsWithinTolerance).IsTrue();
        await Assert.That(result.NearestDistance).IsEqualTo(1e-200);
        await Assert.That(result.SecondNearestDistance).IsEqualTo(1e200);
    }

    [Test]
    public async Task Should_reject_an_invalid_index_or_nonfinite_point()
    {
        await Assert.That(() => PointMatching.FindNearestNeighbor([default], 1, 0)).Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => PointMatching.FindNearestNeighbor([default, new(double.NaN, 0, 0)], 0, 1))
            .Throws<ArgumentException>();
        var body = new Brep([new(default(Point3d))], [], [], [], [], []);
        await Assert.That(() => body.FindNearbyVertex(default, [new(-1)], 1)).Throws<ArgumentOutOfRangeException>();
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("point_neighbor_search", "TEDTOOLKIT_POINT_NEIGHBOR_SEARCH_REFERENCE");
}
