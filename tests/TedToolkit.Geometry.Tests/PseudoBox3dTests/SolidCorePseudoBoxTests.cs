namespace TedToolkit.Geometry.Tests.PseudoBox3dTests;

internal sealed class SolidCorePseudoBoxTests
{
    private static readonly PseudoBox3d Aligned = new(new Bounds3d(0, 0, 0, 2, 3, 4));

    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    [Arguments(3)]
    [Arguments(4)]
    [Arguments(5)]
    [Arguments(6)]
    [Arguments(7)]
    public async Task Should_match_the_native_normal_for_every_set_of_flat_intervals(int mask)
    {
        var native = await Native();
        var s = Math.Sqrt(.5);
        var box = Create(mask, new(s, 0, -s), new(.5, s, .5), new(.5, -s, .5));
        await AssertPlanarity(box, native[$"flat-{mask}"], 1e-12);
    }

    [Test]
    public async Task Should_use_a_normal_perpendicular_to_the_spanning_directions_of_a_skewed_box()
    {
        var native = await Native();
        var box = Create(1, new(1, 0, 0), new(.6, .8, 0), new(0, .8, .6));
        await AssertPlanarity(box, native["skewed-first"], 1e-12);
        await Assert.That(box.IsPlanar(out _, out var normal, out _)).IsTrue();
        await Assert.That(normal.Dot(box.Basis.Second)).IsEqualTo(0).Within(1e-14);
        await Assert.That(normal.Dot(box.Basis.Third)).IsEqualTo(0).Within(1e-14);

        var aligned = Create(1, new(1, 0, 0), new(0, 1, 0), new(0, 0, 1));
        await AssertPlanarity(aligned, native["strict-threshold"], 0);
        await Assert.That(aligned.IsPlanar(out _, out _, out var deviation)).IsTrue();
        await Assert.That(aligned.IsPlanar(out _, out _, out _, deviation)).IsFalse();
    }

    [Test]
    [Arguments("segment", 1, 1, 0)]
    [Arguments("graze", 1, 1, -1)]
    [Arguments("miss", 9, 1, 0)]
    [Arguments("zero-direction", 1, 0, 0)]
    public async Task Should_match_the_native_line_intersection_status_and_parameters(string name, double y, double dx, double dy)
    {
        var native = (await Native())[name];
        var valid = Aligned.TryGetLineCrossings(new(-1, y, 1), new(dx, dy, 0), out var count, out var parameters);
        await Assert.That(valid).IsEqualTo(native[0] == 1);
        await Assert.That(count).IsEqualTo((int)native[1]);
        if (count != 0)
            await Assert.That(parameters).IsEqualTo(new ParameterInterval(native[2], native[3]));
    }

    [Test]
    public async Task Should_match_axis_aligned_distances_and_parallel_projection()
    {
        var native = await Native();
        var distances = native["distance"];
        await Assert.That(Aligned.DistanceTo(new(1, 1, 1))).IsEqualTo(distances[0]);
        await Assert.That(Aligned.DistanceTo(new(5, 1, 1))).IsEqualTo(distances[1]);
        await Assert.That(Aligned.DistanceTo(new(5, 7, 1))).IsEqualTo(distances[2]);
        await Assert.That(Aligned.TryProjectToPlane(PlaneProjection3d.Parallel(default, new(0, 0, 1)), out var projected)).IsTrue();
        var p = native["projection"];
        await Assert.That(projected.GetAxisAlignedBounds()).IsEqualTo(new Bounds3d(p[0], p[1], p[2], p[3], p[4], p[5]));
        await Assert.That(projected.IsPlanar(out _, out var normal, out _)).IsTrue();
        await Assert.That(Math.Abs(normal.Z)).IsEqualTo(1);
    }

    private static async Task AssertPlanarity(PseudoBox3d box, double[] row, double tolerance)
    {
        var planar = box.IsPlanar(out var center, out var normal, out var deviation, tolerance);
        await Assert.That(planar).IsEqualTo(row[0] == 1);
        await Assert.That(center.OffsetFrom(new(row[1], row[2], row[3])).Length).IsLessThan(1e-14);
        await Assert.That(normal.Subtract(new(row[4], row[5], row[6])).Length).IsLessThan(1e-14);
        await Assert.That(deviation).IsEqualTo(row[7]).Within(1e-14);
    }

    private static PseudoBox3d Create(int flatMask, Vector3d first, Vector3d second, Vector3d third)
    {
        var intervals = new Bounds3d(Range(0), Range(1), Range(2));
        return PseudoBox3d.TryCreate(first, second, third, intervals, out var box) ? box :
            throw new InvalidOperationException("Expected an invertible fixture basis.");

        ParameterInterval Range(int axis) => (flatMask & (1 << axis)) != 0 ? new(.5, .5 + 1e-15) : new(-1, 2);
    }

    private static Task<IReadOnlyDictionary<string, double[]>> Native() =>
        SolidCoreReference.ReadObservations("pseudo_box_geometry", "TEDTOOLKIT_PSEUDO_BOX_GEOMETRY_REFERENCE");
}
