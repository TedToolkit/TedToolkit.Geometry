namespace TedToolkit.Geometry.Tests.BSplineSurfaceTests;

internal sealed class CertifiedSplineLineIntersectionTests
{
    [Test]
    [Arguments("nearest-shallow", -1d, 1d, .01, .4)]
    [Arguments("reverse-shallow", 2d, -1d, .01, .6)]
    [Arguments("after-first-root", .46, 1d, .01, .6)]
    [Arguments("closely-spaced", -1d, 1d, 1e-6, .499)]
    public async Task Should_certify_the_archived_valley_crossing(string name, double origin, double direction, double height, double u)
    {
        var native = (await SolidCoreReference.ReadObservations("seeded_surface_rays", "TEDTOOLKIT_SEEDED_SURFACE_RAYS_REFERENCE"))[name];
        const double v = .35;
        const double halfWidth = 1e-4;
        var line = new Line3d(new(origin, v, height), new(direction, 0, 0));
        var t = (u - origin) / direction;
        var proof = Valley().CertifyLineIntersection(line, new(u - halfWidth, v - halfWidth, u + halfWidth, v + halfWidth),
            new(t - halfWidth, t + halfWidth));

        await Assert.That(proof.Status).IsEqualTo(SplineLineIntersectionStatus.UniqueCrossing);
        await Assert.That(proof.SurfaceParameters.Contains(new(u, v))).IsTrue();
        await Assert.That(proof.LineParameter.Contains(t)).IsTrue();
        await Assert.That(proof.SurfaceParameters.U.Contains(native[2], 1e-8)).IsTrue();
        await Assert.That(proof.SurfaceParameters.V.Contains(native[3], 1e-8)).IsTrue();
        await Assert.That(proof.LineParameter.Contains(native[1], 1e-8)).IsTrue();
    }

    [Test]
    public async Task Should_distinguish_a_certified_miss_from_a_tangent_or_an_unsplit_box()
    {
        var surface = Valley();
        var chart = new Bounds2d(.25, .3, .75, .4);
        var line = new Line3d(new(-1, .35, .01), new(1, 0, 0));
        var miss = surface.CertifyLineIntersection(line, chart, new(.8, 1));
        await Assert.That(miss.Status).IsEqualTo(SplineLineIntersectionStatus.Excluded);

        var two = surface.CertifyLineIntersection(line, chart, new(1.2, 1.8));
        await Assert.That(two.Status).IsEqualTo(SplineLineIntersectionStatus.Undecided);
        var tangent = surface.CertifyLineIntersection(line with { Origin = new(-1, .35, 0) }, chart, new(1.2, 1.8));
        await Assert.That(tangent.Status).IsEqualTo(SplineLineIntersectionStatus.Undecided);
        var invalid = surface.CertifyLineIntersection(new(default, default), chart, new(0, 1));
        await Assert.That(invalid.Status).IsEqualTo(SplineLineIntersectionStatus.Undecided);
    }

    [Test]
    public async Task Should_enclose_a_crossing_of_a_rational_patch_in_original_line_units()
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0)],
            [0, 0, 1, 1], [0, 0, 1, 1], [1, 1.2, 1.1, 1.55]);
        var expected = new Point2d(.4, .6);
        var point = surface.Evaluate(expected.X, expected.Y);
        var line = new Line3d(new(point.X, point.Y, 2), new(0, 0, -4));
        var proof = surface.CertifyLineIntersection(line, new(.39, .59, .41, .61), new(.49, .51));
        await Assert.That(proof.Status).IsEqualTo(SplineLineIntersectionStatus.UniqueCrossing);
        await Assert.That(proof.SurfaceParameters.Contains(expected)).IsTrue();
        await Assert.That(proof.LineParameter.Contains(.5)).IsTrue();
    }

    [Test]
    public async Task Should_decide_the_box_on_one_side_of_a_crease_knot()
    {
        var surface = new BSplineSurface(1, 1, [new(0, 0, 0), new(0, 1, 0), new(1, 0, 0), new(1, 1, 0),
            new(2, 0, 1), new(2, 1, 1)], [0, 0, .5, 1, 1], [0, 0, 1, 1]);
        var line = new Line3d(new(.9, .5, 2), new(0, 0, -1));
        var crosses = surface.CertifyLineIntersection(line, new(.3, .3, .7, .7), new(1.5, 2.5));
        var endsAtKnot = surface.CertifyLineIntersection(line, new(.3, .3, .5, .7), new(1.5, 2.5));
        var inside = surface.CertifyLineIntersection(line, new(.4, .4, .49, .6), new(1.5, 2.5));
        await Assert.That(crosses.Status).IsEqualTo(SplineLineIntersectionStatus.Undecided);
        await Assert.That(endsAtKnot.Status).IsEqualTo(SplineLineIntersectionStatus.UniqueCrossing);
        await Assert.That(inside.Status).IsEqualTo(SplineLineIntersectionStatus.UniqueCrossing);
        await Assert.That(inside.SurfaceParameters.Contains(new(.45, .5))).IsTrue();
    }

    [Test]
    public async Task Should_search_both_crossings_and_keep_unresolved_boxes_when_the_budget_runs_out()
    {
        var surface = Valley();
        var line = new Line3d(new(-1, .35, .01), new(1, 0, 0));
        var chart = new Bounds2d(.23, .27, .77, .53);
        var lineRange = new ParameterInterval(1.2, 1.8);
        var result = surface.SearchCertifiedLineIntersections(line, chart, lineRange, boxBudget: 300);
        await Assert.That(result.IsComplete).IsTrue();
        await Assert.That(result.Crossings.Length).IsEqualTo(2);
        await Assert.That(result.Crossings[0].SurfaceParameters.Contains(new(.4, .35))).IsTrue();
        await Assert.That(result.Crossings[1].SurfaceParameters.Contains(new(.6, .35))).IsTrue();
        await Assert.That(result.Crossings[0].LineParameter.Max).IsLessThan(result.Crossings[1].LineParameter.Min);

        var limited = surface.SearchCertifiedLineIntersections(line, chart, lineRange, boxBudget: 1);
        await Assert.That(limited.ExaminedBoxes).IsEqualTo(1);
        await Assert.That(limited.IsComplete).IsFalse();
        await Assert.That(limited.UnresolvedBoxes.Length).IsEqualTo(2);
        await Assert.That(() => surface.SearchCertifiedLineIntersections(line, chart, lineRange, cancellationToken: new(canceled: true)))
            .Throws<OperationCanceledException>();
    }

    private static BSplineSurface Valley() => new(2, 1, [new(0, 0, .25), new(0, 1, .25), new(.5, 0, -.25), new(.5, 1, -.25),
        new(1, 0, .25), new(1, 1, .25)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
}
