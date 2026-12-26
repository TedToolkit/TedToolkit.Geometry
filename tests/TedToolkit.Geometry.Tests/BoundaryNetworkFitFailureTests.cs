namespace TedToolkit.Geometry.Tests;

// solidcore-kernel/src/nurbs/network.rs::a_failed_spline_space_fit_is_refused_with_its_reason.
internal sealed class BoundaryNetworkFitFailureTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_report_a_singular_shared_fit_without_blaming_a_section(bool alongU)
    {
        var source = Sections(2e-8);
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(
            alongU ? source : [], alongU ? [] : source, 1e-10, 1e-5)).Throws<GordonNetworkException>())!;

        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.FitFailed);
        await Assert.That(error.FitFailure.GetValueOrDefault()).IsEqualTo(GordonFitFailure.Singular);
        await Assert.That(error.FitFailure.HasValue).IsTrue();
        await Assert.That(error.UCurveIndex).IsNull();
        await Assert.That(error.VCurveIndex).IsNull();
        await Assert.That(error.IsCrossTangentFit).IsFalse();
        await Assert.That(error.InnerException is ArithmeticException).IsTrue();
    }

    [Test]
    public async Task Should_accept_a_resolvable_spacing_and_keep_geometric_refusals_distinct()
    {
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(Sections(2e-6), [], 1e-10, 1e-5);
        await Assert.That(fit.DeviationBound).IsLessThan(1e-5);
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(Sections(2e-8), [], 1e-6, 1e-5))
            .Throws<GordonNetworkException>())!;
        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.MeetingSectionEnds);
        await Assert.That(error.FitFailure).IsNull();
        await Assert.That(error.InnerException).IsNull();
        await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(Sections(2e-8), [], 1e-10, 1e-5, new(true)))
            .Throws<OperationCanceledException>();
    }

    private static BoundaryNetworkCurve[] Sections(double separation)
    {
        static BoundaryNetworkCurve Section(double y) => BoundaryNetworkCurve.FromPoints([new(0, y, 0), new(1, y, 0)]);
        return [Section(0), Section(separation), Section(500), Section(1000)];
    }
}
