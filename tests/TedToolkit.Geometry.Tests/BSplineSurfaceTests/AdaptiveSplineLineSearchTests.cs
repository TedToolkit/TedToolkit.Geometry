namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class AdaptiveSplineLineSearchTests
{
    [Test]
    [Arguments(0)]
    [Arguments(1)]
    [Arguments(2)]
    public async Task Should_certify_each_root_once_at_a_smooth_internal_split_boundary(int knotMultiplicity)
    {
        var surface = new BSplineSurface(2, 1, [new(0, 0, .25), new(0, 1, .25), new(.5, 0, -.25), new(.5, 1, -.25),
            new(1, 0, .25), new(1, 1, .25)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
        if (knotMultiplicity > 0)
            surface = surface.InsertKnotU(.25, knotMultiplicity).InsertKnotU(.75, knotMultiplicity);
        var line = new Line3d(new(-1, .375, .0625), new(1, 0, 0));
        var result = surface.SearchCertifiedLineIntersections(line, new(0, .25, 1, .5), new(1.1, 1.9), boxBudget: 100);

        await Assert.That(result.ExaminedBoxes).IsLessThanOrEqualTo(100);
        if (knotMultiplicity == 2)
        {
            await Assert.That(result.IsComplete).IsFalse();
            await Assert.That(result.Crossings).IsEmpty();
            await Assert.That(result.UnresolvedBoxes.Any(box => box.Contains(new(.25, .375)))).IsTrue();
            await Assert.That(result.UnresolvedBoxes.Any(box => box.Contains(new(.75, .375)))).IsTrue();
            return;
        }
        await Assert.That(result.IsComplete).IsTrue();
        await Assert.That(result.Crossings.Length).IsEqualTo(2);
        await Assert.That(result.Crossings[0].SurfaceParameters.Contains(new(.25, .375))).IsTrue();
        await Assert.That(result.Crossings[1].SurfaceParameters.Contains(new(.75, .375))).IsTrue();
        await Assert.That(result.Crossings[0].LineParameter.Contains(1.25)).IsTrue();
        await Assert.That(result.Crossings[1].LineParameter.Contains(1.75)).IsTrue();
    }

    [Test]
    public async Task Should_separate_two_close_shallow_crossings_across_an_anisotropic_chart()
    {
        var surface = new BSplineSurface(2, 1, [new(0, 0, .25), new(0, 1, .25), new(.5, 0, -.25), new(.5, 1, -.25),
            new(1, 0, .25), new(1, 1, .25)], [0, 0, 0, 1000, 1000, 1000], [0, 0, .001, .001]);
        var line = new Line3d(new(-1, .35, 1e-6), new(1, 0, 0));
        var result = surface.SearchCertifiedLineIntersections(line, new(490, .00029, 510, .00043), new(1.48, 1.52), boxBudget: 400);

        await Assert.That(result.IsComplete).IsTrue();
        await Assert.That(result.Crossings.Length).IsEqualTo(2);
        await Assert.That(result.Crossings[0].SurfaceParameters.Contains(new(499, .00035))).IsTrue();
        await Assert.That(result.Crossings[1].SurfaceParameters.Contains(new(501, .00035))).IsTrue();
        await Assert.That(result.Crossings[0].LineParameter.Max).IsLessThan(result.Crossings[1].LineParameter.Min);
    }
}
