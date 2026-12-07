namespace TedToolkit.Geometry.Tests;

internal sealed class DistanceQueryTests
{
    [Test]
    [Arguments("pythagorean")]
    [Arguments("diagonal")]
    [Arguments("rounded-difference")]
    [Arguments("tiny")]
    [Arguments("coincident")]
    [Arguments("nonfinite")]
    [Arguments("point-overflow")]
    public async Task Should_certify_the_rounded_native_point_distance(string name)
    {
        var row = (await Native())[name];
        var (first, other) = name switch
        {
            "pythagorean" => (default(Point3d), new Point3d(3, 4, 12)),
            "diagonal" => (new(1, 2, 3), new(2, 3, 4)),
            "rounded-difference" => (new(9_007_199_254_740_992, 0, 0), new(-1, 0, 0)),
            "tiny" => (default, new(1e-200, 0, 0)),
            "coincident" => (new(1e200, 0, 0), new(1e200, 0, 0)),
            "nonfinite" => (default, new(double.NaN, 0, 0)),
            "point-overflow" => (default, new(1e200, 0, 0)),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        var accepted = first.TryGetDistance(other, out var distance);
        await Assert.That(accepted).IsEqualTo(row[0] == 1);
        if (!accepted)
        {
            await Assert.That(distance).IsEqualTo(default(DistanceWithError));
            return;
        }

        await Assert.That(distance.Value).IsEqualTo(row[1]);
        await Assert.That(distance.ErrorBound).IsGreaterThanOrEqualTo(0);
        // Bound widths can differ because the native interval arithmetic widens exact zeros.
        await Assert.That(distance.ErrorBound).IsLessThanOrEqualTo(2 * row[2]);
        if (name == "rounded-difference")
            await Assert.That(distance.ErrorBound).IsGreaterThanOrEqualTo(1);
        if (name == "tiny")
            await Assert.That(distance.ErrorBound).IsGreaterThanOrEqualTo(1e-200);
        if (name == "coincident")
            await Assert.That(distance.ErrorBound).IsEqualTo(0);
    }

    [Test]
    public async Task Should_measure_the_position_of_the_requested_vertex()
    {
        var row = (await Native())["vertex"];
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 1, 2, 3);
        var vertex = Enumerable.Range(0, body.Vertices.Length).Select(i => new BrepVertexId(i))
            .Single(id => body.GetVertex(id).Point == default);
        await Assert.That(body.TryGetVertexDistance(vertex, new(3, 4, 12), out var result)).IsTrue();
        await Assert.That(result.Value).IsEqualTo(row[1]);
        await Assert.That(result.ErrorBound).IsLessThan(1e-13);
    }

    [Test]
    [Arguments("box-inner")]
    [Arguments("box-outer")]
    [Arguments("box-point")]
    [Arguments("box-nonfinite")]
    [Arguments("box-overflow")]
    public async Task Should_measure_to_the_farthest_corner(string name)
    {
        var row = (await Native())[name];
        var (box, point) = name switch
        {
            "box-inner" => (new Bounds3d(default, new(4, 5, 6)), new Point3d(2, 1, 2)),
            "box-outer" => (new Bounds3d(new(4, 5, 6), default), new(5, 1, 2)),
            "box-point" => (new Bounds3d(new Point3d(1, 1, 1)), new(4, 5, 13)),
            "box-nonfinite" => (new Bounds3d(default, new(1, 0, 0)), new(double.PositiveInfinity, 0, 0)),
            "box-overflow" => (new Bounds3d(default, new(1e200, 0, 0)), default),
            _ => throw new ArgumentOutOfRangeException(nameof(name)),
        };
        if (row[0] == 0)
            await Assert.That(() => box.MaximumDistanceToPoint(point)).Throws<ArgumentException>();
        else
            await Assert.That(box.MaximumDistanceToPoint(point)).IsEqualTo(row[0] == 2 ? double.PositiveInfinity : row[1]);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("distance_queries", "TEDTOOLKIT_DISTANCE_QUERIES_REFERENCE");
}
