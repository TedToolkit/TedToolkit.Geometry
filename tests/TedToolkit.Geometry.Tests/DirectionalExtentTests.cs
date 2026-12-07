namespace TedToolkit.Geometry.Tests;

internal sealed class DirectionalExtentTests
{
    private static readonly Bounds3d Box = new(new Point3d(-1, 0, 2), new(3, 5, 4));

    [Test]
    [Arguments("axis", 0, 0, 0, 0, 0, 1)]
    [Arguments("slanted", 0, 0, 0, .6, 0, -.8)]
    [Arguments("reversed", 1, 1, 1, -1, 0, 0)]
    [Arguments("scaled", 1, 1, 1, 1, 2, 2)]
    [Arguments("inside", 1, 3, 3, -2, 3, -1)]
    [Arguments("zero-direction", 1, 1, 1, 0, 0, 0)]
    public async Task Should_match_the_extreme_corner_projections(string name, double x, double y, double z,
        double dx, double dy, double dz)
    {
        var row = (await Native())[name];
        var origin = new Point3d(x, y, z);
        var direction = new Vector3d(dx, dy, dz);
        await Assert.That(Box.TryGetProjectionRange(origin, direction, out var range)).IsTrue();
        await Assert.That(range.Min).IsEqualTo(row[0]).Within(1e-13);
        await Assert.That(range.Max).IsEqualTo(row[1]).Within(1e-13);
        var smallest = double.PositiveInfinity;
        var largest = double.NegativeInfinity;
        for (var i = 0; i < 8; i++)
        {
            var point = new Point3d((i & 1) == 0 ? Box.Min.X : Box.Max.X, (i & 2) == 0 ? Box.Min.Y : Box.Max.Y,
                (i & 4) == 0 ? Box.Min.Z : Box.Max.Z);
            var value = point.OffsetFrom(origin).Dot(direction);
            smallest = Math.Min(smallest, value);
            largest = Math.Max(largest, value);
        }
        await Assert.That(range.Min).IsEqualTo(smallest);
        await Assert.That(range.Max).IsEqualTo(largest);
    }

    [Test]
    [Arguments("plane-front", 0, 0, 1)]
    [Arguments("plane-back", 6, 0, 1)]
    [Arguments("plane-touching", 2, 0, 1)]
    [Arguments("plane-crossing", 3, 0, 1)]
    [Arguments("plane-slanted", -5, .6, .8)]
    [Arguments("plane-reversed", 0, 0, -1)]
    public async Task Should_return_the_signed_nearest_distance_to_an_oriented_plane(string name, double z, double dx, double dz)
    {
        var row = (await Native())[name];
        await Assert.That(Box.TryGetSignedDistanceToPlane(new(0, 0, z), new(dx, 0, dz), out var distance)).IsTrue();
        await Assert.That(distance).IsEqualTo(row[0]).Within(1e-13);
    }

    [Test]
    public async Task Should_preserve_the_sign_when_the_product_of_corner_distances_would_underflow()
    {
        var native = await Native();
        await Assert.That(native["plane-tiny"].Single()).IsEqualTo(0d);
        var tiny = new Bounds3d(new Point3d(0, 0, 1e-200), new(1, 1, 2e-200));
        await Assert.That(tiny.TryGetSignedDistanceToPlane(default, new(0, 0, 1), out var d)).IsTrue();
        await Assert.That(d).IsEqualTo(1e-200);
    }

    [Test]
    public async Task Should_reject_unbounded_boxes_invalid_plane_normals_and_unrepresentable_ranges()
    {
        await Assert.That(Bounds3d.Unbounded.TryGetProjectionRange(default, new(0, 0, 1), out _)).IsFalse();
        await Assert.That(Bounds3d.Empty.TryGetProjectionRange(default, new(0, 0, 1), out _)).IsFalse();
        await Assert.That(Box.TryGetSignedDistanceToPlane(default, new(2, 0, 0), out _)).IsFalse();
        await Assert.That(Box.TryGetProjectionRange(default, new(0, 0, double.NaN), out _)).IsFalse();
        var huge = new Bounds3d(new Point3d(1e308, 0, 0));
        await Assert.That(huge.TryGetProjectionRange(new(-1e308, 0, 0), new(1, 0, 0), out _)).IsFalse();
        await Assert.That(huge.TryGetProjectionRange(new(-1e308, 0, 0), default, out var zero)).IsTrue();
        await Assert.That(zero).IsEqualTo(new ParameterInterval(0));
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("directional_extent", "TEDTOOLKIT_DIRECTIONAL_EXTENT_REFERENCE");
}
