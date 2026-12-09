namespace TedToolkit.Geometry.Tests;

internal sealed class EllipseCurvatureRadiusTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_find_the_native_ten_by_four_radius_at_both_major_axis_ends(bool majorAlongX)
    {
        // SolidCore eval/tests.rs::curve_jets_are_exact_on_every_kind uses this frame and these radii.
        await Assert.That(Frame3d.TryCreate(new(1, 2, 3), new(.6, .8, 0), new(-.8, .6, 0), out var frame)).IsTrue();
        var ellipse = new Ellipse3d(frame, majorAlongX ? 10 : 4, majorAlongX ? 4 : 10);
        var result = ellipse.FindMinimumCurvatureRadius();

        await Assert.That(result).IsNotNull();
        var minimum = result!.Value;
        await Assert.That(minimum.Radius).IsEqualTo(1.6);
        await Assert.That(minimum.Parameter).IsEqualTo(majorAlongX ? 0 : Math.PI / 2);

        foreach (var sign in new[] { 1, -1 })
        {
            var parameter = sign > 0 ? minimum.Parameter : minimum.Parameter + Math.PI;
            var point = frame.EvaluatePlane(majorAlongX ? new(10 * sign, 0) : new(0, 10 * sign));
            var jet = ellipse.EvaluateJet(parameter);
            await Assert.That(jet.Position).IsEqualTo(point);
            await Assert.That(jet.TryGetSignedCurvature(frame.ZAxis, out var curvature)).IsTrue();
            await Assert.That(Math.Abs(curvature)).IsEqualTo(.625).Within(1e-12);
        }

        var minorParameter = majorAlongX ? Math.PI / 2 : 0;
        await Assert.That(ellipse.EvaluateJet(minorParameter).TryGetSignedCurvature(frame.ZAxis, out var minorCurvature)).IsTrue();
        await Assert.That(Math.Abs(minorCurvature)).IsEqualTo(.04).Within(1e-12);
    }

    [Test]
    [Arguments(600, 580, 560)]
    [Arguments(-580, -600, -620)]
    [Arguments(1000, -35, -1070)]
    public async Task Should_preserve_a_representable_minimum_at_extreme_scales(int major, int minor, int expected)
    {
        var ellipse = new Ellipse3d(default, Math.ScaleB(1, major), Math.ScaleB(1, minor));
        var minimum = ellipse.FindMinimumCurvatureRadius();

        await Assert.That(minimum).IsEqualTo(new EllipseCurvatureRadiusMinimum(0, Math.ScaleB(1, expected)));
    }

    [Test]
    public async Task Should_keep_a_constant_radius_and_decline_an_unrepresentable_minimum()
    {
        var circle = new Ellipse3d(default, double.Epsilon, double.Epsilon);
        var tooFlat = new Ellipse3d(default, Math.ScaleB(1, 1000), Math.ScaleB(1, -40));

        await Assert.That(circle.FindMinimumCurvatureRadius()).IsEqualTo(new EllipseCurvatureRadiusMinimum(0, double.Epsilon));
        await Assert.That(tooFlat.FindMinimumCurvatureRadius()).IsNull();
        await Assert.That(default(Ellipse3d).FindMinimumCurvatureRadius()).IsNull();
    }
}
