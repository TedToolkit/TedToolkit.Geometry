namespace TedToolkit.Geometry.Tests.BrepPrimitivesTests;

internal sealed class RotationalSweepFlatCapsTests
{
    /// <summary>Replays the capped refusals in SolidCore #22036 for a square outside the rotation axis.</summary>
    [Test]
    [Arguments(0d, 1d, 0d, 90d)]
    [Arguments(0d, 1d, 0d, 270d)]
    [Arguments(0d, -1d, 5d, 90d)]
    [Arguments(1e-12, 1d, 0d, 90d)]
    public async Task Should_refuse_the_pinned_capped_turns_that_stay_in_the_profile_plane(
        double axisX, double axisZ, double baseZ, double degrees)
    {
        var profile = Square();
        Action sweep = () => BrepPrimitives.CreateRotationalSweep(profile, new(0, 0, baseZ), new(axisX, 0, axisZ),
            degrees, capEnds: true);

        await Assert.That(sweep).Throws<ArgumentException>().WithMessageMatching("*capped rotation stays within tolerance*");
    }

    /// <summary>Checks the pinned shallow solid and its analytic volume from the swept flux through the profile.</summary>
    [Test]
    public async Task Should_keep_the_pinned_tilted_quarter_turn_with_real_volume()
    {
        var (sine, cosine) = Math.SinCos(.4 * Math.PI / 180);
        var body = BrepPrimitives.CreateRotationalSweep(Square(), default, new(sine, 0, cosine), 90, capEnds: true);

        await Assert.That(body.IsManifoldSolid).IsTrue();
        await Assert.That(body.Faces.Length).IsEqualTo(6);
        await Assert.That(body.GetVolume(1e-8)).IsEqualTo(2 * Math.PI * sine).Within(1e-8);
    }

    /// <summary>Distinguishes two profile sizes at the same tilt and model-space tolerance.</summary>
    [Test]
    public async Task Should_use_model_space_lift_instead_of_the_axis_angle_alone()
    {
        const double scale = 10;
        var (sine, cosine) = Math.SinCos(4e-6);
        var axis = new Vector3d(sine, 0, cosine);
        var small = Square(.1);
        Action smallSweep = () => BrepPrimitives.CreateRotationalSweep(small, default, axis, 90, capEnds: true);

        await Assert.That(smallSweep).Throws<ArgumentException>().WithMessageMatching("*capped rotation stays within tolerance*");

        var large = BrepPrimitives.CreateRotationalSweep(Square(scale), default, axis, 90, capEnds: true);
        var expected = 2 * Math.PI * sine * scale * scale * scale;
        await Assert.That(large.IsManifoldSolid).IsTrue();
        await Assert.That(large.GetVolume(1e-8)).IsEqualTo(expected).Within(expected * 1e-6);
    }

    /// <summary>Retains the four planar swept faces when the same turn has no caps.</summary>
    [Test]
    public async Task Should_keep_the_uncapped_turn_about_the_profile_normal()
    {
        var body = BrepPrimitives.CreateRotationalSweep(Square(), default, new(0, 0, 1), 90, capEnds: false);

        await Assert.That(body.IsManifoldSolid).IsFalse();
        await Assert.That(body.Faces.Length).IsEqualTo(4);
        await Assert.That(body.Vertices.ToArray().All(vertex => vertex.Point.Z == 0)).IsTrue();
    }

    private static BSplineCurve[] Square(double scale = 1)
    {
        Point3d[] corners = [new(2 * scale, 0, 0), new(4 * scale, 0, 0), new(4 * scale, 2 * scale, 0), new(2 * scale, 2 * scale, 0)];
        return Enumerable.Range(0, corners.Length).Select(i =>
            new LineSegment3d(corners[i], corners[(i + 1) % corners.Length]).ToBSplineCurve()).ToArray();
    }
}
