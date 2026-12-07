namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeParameterPartitionTests
{
    /// <summary>Replays the native subdivision including smooth knot planes, volume boundaries, and missed plane rectangles.</summary>
    [Test]
    [Arguments("interior", -.5, 8.8, 1.1, 9.2, 3)]
    [Arguments("boundary", -2d, 8.8, 3d, 9.2, 5)]
    [Arguments("outside", -.5, 10.8, 1.1, 11.2, 1)]
    public async Task Should_partition_at_bounded_volume_knot_planes(string scenario, double u0, double v0, double u1,
        double v1, int expectedPieces)
    {
        var native = (await CurvatureSampleReference.Read())[$"spline-volume-partition-{scenario}"];
        var volume = BSplineVolumeFixture.Create();
        var line = new LineSegment3d(new(u0, v0, .8), new(u1, v1, 3.2));
        var parts = volume.PartitionParameterCurve(line.ToBSplineCurve(new(native[0], native[1])));
        await Assert.That(parts.Length).IsEqualTo(expectedPieces);
        await Assert.That(parts.Length).IsEqualTo((native.Length - 2) / 2);
        for (var i = 0; i < parts.Length; i++)
        {
            await Assert.That(parts[i].Min).IsEqualTo(native[2 + 2 * i]).Within(2e-10);
            await Assert.That(parts[i].Max).IsEqualTo(native[3 + 2 * i]).Within(2e-10);
        }
    }

    /// <summary>Checks the source parameters of rational crossings, restricted intervals, and coincident knot planes.</summary>
    [Test]
    public async Task Should_keep_original_parameters_and_merge_simultaneous_crossings()
    {
        var volume = BSplineVolumeFixture.Create();
        var curve = new BSplineCurve(1, [new(-.5, 9, 1), new(.5, 9, 3)], [2, 2, 6, 6], [1, 3]);
        var parts = volume.PartitionParameterCurve(curve, new(2.5, 3.5));
        await Assert.That(parts.Length).IsEqualTo(2);
        await Assert.That(parts[0].Min).IsEqualTo(2.5);
        await Assert.That(parts[0].Max).IsEqualTo(3d).Within(2e-13);
        await Assert.That(parts[1].Min).IsEqualTo(parts[0].Max);
        await Assert.That(parts[1].Max).IsEqualTo(3.5);
    }

    /// <summary>Confirms that a smooth lattice keeps the original interval even when the curve crosses the outer boundary.</summary>
    [Test]
    public async Task Should_keep_the_requested_interval_of_a_smooth_lattice()
    {
        var volume = new BSplineVolume(1, 1, 1, new Point3d[8], [0, 0, 1, 1], [0, 0, 1, 1], [0, 0, 1, 1]);
        var line = new LineSegment3d(new(-1, .5, .5), new(2, .5, .5)).ToBSplineCurve();
        var domain = new ParameterInterval(.1, .9);
        var parts = volume.PartitionParameterCurve(line, domain);
        await Assert.That(parts.Length).IsEqualTo(1);
        await Assert.That(parts[0]).IsEqualTo(domain);
        await Assert.That(() => volume.PartitionParameterCurve(line, ParameterInterval.Empty))
            .Throws<ArgumentOutOfRangeException>();
    }
}
