namespace TedToolkit.Geometry.Tests;

internal sealed class WeldBeadTransverseCutTests
{
    [Test]
    public async Task Should_fit_the_cylindrical_support_curve_in_the_cut_plane()
    {
        var cylinder = new CylinderSurface3d(Frame3d.Identity, 5);
        var plane = new PlanarSurface3d(default, new(0, 0, 1), new(1, 0, 0));
        var joint = new LineSegment3d(new(5, 0, 0), new(5, 0, 10));
        var evaluator = new WeldBeadStationEvaluator(joint, new(cylinder), new(plane));
        const double tolerance = 1e-6;
        var created = evaluator.TryCreateTransverseCut(.4, 2, 1, .3, tolerance, out var result, out var failure);
        await Assert.That(created).IsTrue().Because(failure.ToString());
        var cut = result!;
        await Assert.That(cut.MaximumSampleDeviation).IsLessThanOrEqualTo(tolerance);
        var root = joint.Evaluate(.4);
        var toe = cylinder.Evaluate(-2 * Math.Asin(.2), 4);
        await Assert.That(cut.FirstSupportCurve.Evaluate(0)).IsEqualTo(root);
        await Assert.That(cut.FirstSupportCurve.Evaluate(1).OffsetFrom(toe).Length).IsEqualTo(0).Within(1e-9);
        await Assert.That(cut.SecondSupportCurve.Evaluate(0)).IsEqualTo(root);
        await Assert.That(cut.SecondSupportCurve.Evaluate(1).OffsetFrom(new(6, 0, 4)).Length).IsEqualTo(0).Within(1e-9);
        await Assert.That(cut.Section.Evaluate(0).OffsetFrom(toe).Length).IsEqualTo(0).Within(1e-9);
        await Assert.That(cut.Section.Evaluate(1).OffsetFrom(new(6, 0, 4)).Length).IsEqualTo(0).Within(1e-9);
        for (var i = 0; i <= 20; i++)
        {
            var p = cut.FirstSupportCurve.Evaluate(i / 20d);
            await Assert.That(p.Z).IsEqualTo(4).Within(1e-10);
            await Assert.That(double.Hypot(p.X, p.Y)).IsEqualTo(5).Within(2 * tolerance);
        }
    }
}
