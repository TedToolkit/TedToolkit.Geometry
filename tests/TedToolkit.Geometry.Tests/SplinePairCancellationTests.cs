using TedToolkit.Geometry.Tests.SurfaceIntersectionsTests;

namespace TedToolkit.Geometry.Tests;

internal sealed class SplinePairCancellationTests
{
    [Test]
    public async Task Should_honor_the_callers_token_at_the_spline_support_handoff_and_allow_a_retry(
        CancellationToken cancellationToken)
    {
        var first = IntersectSplinesTests.Graph(0);
        var second = IntersectSplinesTests.Graph(1);
        using var source = new CancellationTokenSource();
        source.Cancel();

        // Exercise the spline handoff directly so an earlier Boolean entry check cannot satisfy this assertion.
        var error = await Assert.That(() => Intersect(source.Token)).Throws<OperationCanceledException>();
        await Assert.That(error!.CancellationToken).IsEqualTo(source.Token);

        var retry = Intersect(cancellationToken);
        await Assert.That(retry.Curves.Length).IsEqualTo(1);
        await Assert.That(retry.Curves[0].Kind).IsEqualTo(SplineSectionKind.Crossing);

        SplineSurfaceIntersection Intersect(CancellationToken token) =>
            SurfaceIntersections.IntersectSplineSupports(first, first.ActiveSurfaceBounds, second, second.ActiveSurfaceBounds,
                1e-6, useTrimBoundaries: true, cancellationToken: token);
    }

    [Test]
    public async Task Should_leave_returned_trim_correspondence_usable_after_the_discovery_call_is_canceled(
        CancellationToken cancellationToken)
    {
        var first = IntersectSplinesTests.Graph(0);
        var second = IntersectSplinesTests.Graph(0, reverse: true);
        using var source = new CancellationTokenSource();
        var result = SurfaceIntersections.IntersectSplineSupports(first, first.ActiveSurfaceBounds, second,
            second.ActiveSurfaceBounds, 1e-6, useTrimBoundaries: true, cancellationToken: source.Token);
        source.Cancel();

        var trim = new BSplineCurve(1, [new(.125, .25, 0), new(.625, .75, 0)], [0, 0, 1, 1]);
        var mapped = result.TrimCharts!.Value.FirstToSecond(trim, cancellationToken).Single().Target;
        await Assert.That(mapped.Evaluate(0)).IsEqualTo(new Point3d(.875, .25, 0));
        await Assert.That(mapped.Evaluate(1)).IsEqualTo(new Point3d(.375, .75, 0));
    }
}
