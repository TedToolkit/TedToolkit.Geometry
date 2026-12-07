namespace TedToolkit.Geometry.Tests;

internal sealed class GetEdgeSeamNormalAngleTests
{
    /// <summary>Verifies the topology entry point measures a square seam.</summary>
    [Test]
    public async Task Should_match_the_native_box_angle()
    {
        var body = BrepPrimitives.CreateBox(Frame3d.Identity, 10, 6, 4);
        await SeamReportReference.CheckAngle("box", body.GetEdgeSeamNormalAngle(new(0)));
    }

    /// <summary>Verifies that two uses of the same periodic face do not constitute a two-face seam.</summary>
    [Test]
    public async Task Should_reject_a_periodic_self_seam()
    {
        var body = BrepPrimitives.CreateCylinder(Frame3d.Identity, 3, 4);
        var seam = SeamReportReference.PeriodicSelfSeam(body);
        var expected = (await CurvatureSampleReference.Read())["seam-report-invalid"];
        await Assert.That(expected[6]).IsEqualTo(1d);
        Action read = () => body.GetEdgeSeamNormalAngle(seam);
        await Assert.That(read).Throws<ArgumentException>();
    }
}
