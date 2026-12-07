namespace TedToolkit.Geometry.Tests;

internal sealed class VolumeDomainQueryTests
{
    /// <summary>Compares placed point-domain decisions in both coordinate spaces with SolidCore.</summary>
    [Test]
    public async Task Should_classify_bend_points_in_local_and_placed_coordinates()
    {
        Frame3d.TryCreate(new(3, -2, 1.5), new(1, 0, 0), new(0, .8, -.6), out var frame);
        var map = new BendVolume(frame, 2.5, 1e-4);
        var native = (await CurvatureSampleReference.Read())["volume-domain-points"];
        Point3d[] points = [new(2, 4, 1), new(2, 8, 1), default];
        for (var i = 0; i < points.Length; i++)
        {
            await Assert.That(map.ContainsParameters(points[i])).IsEqualTo(native[2 * i] == 1);
            await Assert.That(map.ContainsModelPoint(frame.ToWorld(points[i]))).IsEqualTo(native[2 * i + 1] == 1);
        }
        await Assert.That(map.ContainsModelPoint(new(double.NaN, 0, 0))).IsFalse();
    }

    /// <summary>Replays segment cases for the unbend seam, radial singularity and endpoint contact.</summary>
    [Test]
    public async Task Should_test_the_cut_and_the_supporting_line_radius()
    {
        var map = new UnbendVolume(Frame3d.Identity, 2.5, 1e-4);
        var native = (await CurvatureSampleReference.Read())["volume-domain-segments"];
        LineSegment3d[] segments =
        [
            new(new(-1, -1, 0), new(-1, 1, 0)),
            new(new(1, -1, 0), new(1, 1, 0)),
            new(new(0, -1, 0), new(0, 1, 3)),
            new(new(5e-5, 0, 0), new(5e-5, 0, 2)),
            new(new(1, 1, 0), new(1, 1, 2)),
            new(default, default),
            new(new(1, 0, 0), new(2, 0, 0)),
            new(new(-1, -1, 0), new(-1, 0, 1)),
        ];
        for (var i = 0; i < segments.Length; i++)
            await Assert.That(map.ContainsParameterSegment(segments[i])).IsEqualTo(native[i] == 1);
    }

    /// <summary>Verifies that a composition checks the actual input to each stage.</summary>
    [Test]
    public async Task Should_check_each_stage_before_evaluating_it()
    {
        var twist = new TwistVolume(Frame3d.Identity, 6);
        var bend = new BendVolume(Frame3d.Identity, 2.5, 1e-4);
        var map = twist.Then(bend);
        var native = (await CurvatureSampleReference.Read())["volume-domain-chain"];
        await Assert.That(map.ContainsParameters(new(2, 1, 0))).IsEqualTo(native[0] == 1);
        await Assert.That(native[0]).IsEqualTo(1d);
        await Assert.That(map.ContainsParameters(new(2, 8, 0))).IsEqualTo(native[1] == 1);
        // The final image is inside the bend domain even though the input to that stage is outside.
        var outside = new Point3d(2, 16, 0);
        await Assert.That(bend.ContainsParameters(map.Evaluate(outside))).IsTrue();
        await Assert.That(native[2]).IsEqualTo(1d);
        await Assert.That(map.ContainsParameters(outside)).IsFalse();

        var shift = new AffineVolume(Transform3d.Identity.Translate(new(0, 7, 0)));
        await Assert.That(shift.Then(map).ContainsModelPoint(new(2, 1, 0))).IsFalse();
        await Assert.That(shift.Then(map).ContainsModelPoint(new(2, -1, 0))).IsTrue();
        await Assert.That(twist.ContainsParameters(new(2e8, 0, 0))).IsTrue();
    }
}
