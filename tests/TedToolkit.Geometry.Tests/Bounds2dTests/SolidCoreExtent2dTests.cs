namespace TedToolkit.Geometry.Tests;

internal sealed class SolidCoreExtent2dTests
{
    private static readonly Bounds2d Unit = new(0, 0, 1, 1);

    [Test]
    public async Task Should_match_native_extent_arithmetic()
    {
        var native = await Native();
        var bounds = new Bounds2d(1, 2, 3, 4);
        var overlap = new Bounds2d(0, 0, 4, 3);
        var separate = new Bounds2d(-4, -2, -3, -1);
        await AssertBounds(bounds.Union(separate), native["union"]);
        await Assert.That(bounds.TryIntersect(overlap, out var intersection)).IsTrue();
        await AssertBounds(intersection, native["intersection"]);
        var relations = native["relations"];
        await Assert.That(bounds.TryIntersect(separate, out _)).IsEqualTo(relations[0] == 1d);
        await Assert.That(bounds.IsDisjointFrom(separate)).IsEqualTo(relations[1] == 1d);
        await Assert.That(bounds.IsDisjointFrom(overlap)).IsEqualTo(relations[2] == 1d);
        await Assert.That(bounds.MaximumBoundaryDistanceTo(separate)).IsEqualTo(relations[3]);
        await AssertBounds(bounds.Scale(.5, -2), native["scale"]);

        var unbounded = ParameterInterval.Unbounded;
        await AssertBounds(new Bounds2d(unbounded.Min, 0, 1, unbounded.Max).Expand(1), native["expand-unbounded"]);
    }

    [Test]
    [Arguments("corner", 0d, 1d)]
    [Arguments("interior", .5, .5)]
    [Arguments("outside", 4d, 5d)]
    [Arguments("support-line", 0d, 3d)]
    public async Task Should_match_native_supporting_edges_and_outside_distances(string name, double u, double v)
    {
        var native = await Native();
        var row = native[name];
        var point = new Point2d(u, v);
        await Assert.That(Unit.Contains(point, out var distance)).IsEqualTo(row[0] == 1d);
        await Assert.That(distance).IsEqualTo(row[1]).Within(1e-14);
        await Assert.That((int)Unit.GetBoundaryEdges(point)).IsEqualTo((int)row[2]);
        await Assert.That(Unit.TryGetBoundaryInwardVector(point, out var inward)).IsEqualTo(row[3] == 1d);
        await Assert.That(inward).IsEqualTo(new Vector2d(row[4], row[5]));
    }

    [Test]
    public async Task Should_match_native_inversion_and_mapping_for_a_collapsed_axis()
    {
        var native = await Native();
        var row = native["map"];
        var thin = new Bounds2d(0, 0, 0, 1);
        await Assert.That(thin.TryInvert(new(0, .5), out var uv)).IsTrue();
        await Assert.That(uv).IsEqualTo(new Point2d(row[0], row[1]));
        await Assert.That(thin.TryMapTo(new(0, .5), new(1, 2, 3, 4), out var mapped, transpose: true)).IsTrue();
        await Assert.That(mapped).IsEqualTo(new Point2d(row[2], row[3]));
        await Assert.That(thin.TryInvert(new(2, .5), out _)).IsEqualTo(row[4] == 0d);
    }

    [Test]
    [Arguments("diagonal", .5, .5, 2d, 1d, 1d)]
    [Arguments("outward", 0d, .5, -1d, 0d, 1d)]
    [Arguments("reverse", .5, .5, 0d, 1d, -2d)]
    [Arguments("miss", -1d, 2d, 1d, 0d, 1d)]
    public async Task Should_match_native_clipping_and_infinite_line_intersection(
        string name, double u, double v, double du, double dv, double end)
    {
        var native = await Native();
        var row = native[name];
        var origin = new Point2d(u, v);
        var direction = new Vector2d(du, dv);
        await Assert.That(Unit.ClipLine(origin, direction, end)).IsEqualTo(row[0]).Within(1e-14);
        await Assert.That(Unit.TryIntersectLine(origin, direction, out var interval)).IsEqualTo(row[1] == 1d);
        if (row[1] == 1d)
        {
            await Assert.That(interval.Min).IsEqualTo(row[2]).Within(1e-14);
            await Assert.That(interval.Max).IsEqualTo(row[3]).Within(1e-14);
        }
    }

    private static async Task AssertBounds(Bounds2d bounds, double[] row)
    {
        await Assert.That(bounds.Min).IsEqualTo(new Point2d(row[0], row[1]));
        await Assert.That(bounds.Max).IsEqualTo(new Point2d(row[2], row[3]));
        await Assert.That(bounds.IsBounded).IsEqualTo(row[4] == 1d);
        await Assert.That(bounds.HasNegativeArea).IsEqualTo(row[5] == 1d);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("extent2d", "TEDTOOLKIT_EXTENT2D_REFERENCE");
}
