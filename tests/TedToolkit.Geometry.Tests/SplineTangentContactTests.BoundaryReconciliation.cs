namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("deferred-nothing-traced")]
    [Arguments("deferred-crossing-along")]
    [Arguments("deferred-near-tangent-reversed")]
    [Arguments("deferred-tangent-retained")]
    [Arguments("deferred-curved-excursion")]
    [Arguments("deferred-curved-along")]
    [Arguments("deferred-past-edge-end")]
    [Arguments("deferred-gap-refused")]
    public async Task Should_match_pinned_reconciliation_of_touching_points_and_traced_curves(string name)
    {
        var native = (await ReadObservations())[name];
        var floor = BoundaryPlane((u, v) => new(u, v, 0));
        var gap = name == "deferred-gap-refused" ? 2 * Tolerance : 0;
        var wall = BoundaryPlane((u, v) => new(u, .5, v + gap));
        var a = new Point3d(.2, .5, 0);
        var sample = new SurfaceIntersectionSample(a, new(.2, .5), new(.2, 0));
        var edge = BoundaryLine(new(0, .5, 0), new(1, .5, 0));
        var boundary = new SplineBoundaryIntersection([], [sample], [], [new(sample, edge)]);
        var reverse = name == "deferred-near-tangent-reversed";
        var end = name == "deferred-past-edge-end" ? 1.2 : .3;
        var space = name switch
        {
            "deferred-nothing-traced" or "deferred-gap-refused" => null,
            "deferred-curved-excursion" => BoundaryWave(64 * Tolerance / 6),
            "deferred-curved-along" => BoundaryWave(.4 * Tolerance),
            "deferred-past-edge-end" => BoundaryLine(a, new(end, .5, 0)),
            _ => BoundaryLine(a, new(end, .5, .5 * Tolerance)),
        };
        var kind = name switch
        {
            "deferred-tangent-retained" => SplineSectionKind.Tangent,
            "deferred-near-tangent-reversed" => SplineSectionKind.NearTangent,
            _ => SplineSectionKind.Crossing,
        };
        SplineSurfaceIntersectionCurve[] curves = space is null ? [] :
            [new(Orient(space), Orient(BoundaryLine(new(.2, .5, 0), new(end, .5, 0))),
                Orient(BoundaryLine(new(.2, 0, 0), new(end, 0, 0))), 0, 0, kind)];
        var existing = new SplineSurfaceIntersection(curves, [], [], [], null);

        var hit = SurfaceIntersections.ReconcileSplineBoundaryContacts(floor, Full, wall, Full, boundary, existing);

        await Assert.That(hit.Curves.Length).IsEqualTo((int)native[0]);
        await Assert.That(hit.Points.Length).IsEqualTo((int)native[1]);
        if (!hit.Curves.IsEmpty)
            await Assert.That(ReferenceEquals(hit.Curves[0], curves[0])).IsTrue();
        if (!hit.Points.IsEmpty)
        {
            await Assert.That(hit.Points[0].Point.OffsetFrom(a).Length).IsLessThanOrEqualTo(1e-14);
            await Assert.That(hit.Points[0].FirstParameters).IsEqualTo(sample.FirstParameters);
            await Assert.That(hit.Points[0].SecondParameters).IsEqualTo(sample.SecondParameters);
        }
        await Assert.That(existing.Curves.Length).IsEqualTo(curves.Length);
        await Assert.That(existing.Points.Length).IsEqualTo(0);

        BSplineCurve Orient(BSplineCurve curve) => reverse ? curve.Reverse() : curve;
    }

    [Test]
    public async Task Should_restore_a_corner_contact_from_the_boundary_query_when_tracing_produced_nothing()
    {
        var floor = BoundaryPlane((u, v) => new(u, v, 0));
        var other = BoundaryPlane((u, v) => new(1 + u, -u, 2 * v - 1));
        var boundary = SurfaceIntersections.FindSplineBoundaryIntersections(floor, Full, other, Full);
        var traced = SurfaceIntersections.FindSplineContactSections(floor, Full, other, Full, boundary.StartPoints);

        var once = SurfaceIntersections.ReconcileSplineBoundaryContacts(floor, Full, other, Full, boundary, traced);
        var twice = SurfaceIntersections.ReconcileSplineBoundaryContacts(floor, Full, other, Full, boundary, once);

        await Assert.That(traced.Points.IsEmpty).IsTrue();
        await Assert.That(once.Points.ToArray()).IsEquivalentTo(boundary.TouchingPoints.ToArray());
        await Assert.That(once.Points.Length).IsEqualTo(1);
        await Assert.That(ReferenceEquals(once, twice)).IsTrue();
        await Assert.That(() => SurfaceIntersections.ReconcileSplineBoundaryContacts(floor, Full, other, Full, boundary, traced,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static BSplineCurve BoundaryLine(Point3d from, Point3d to) => new(1, [from, to], [0, 0, 1, 1]);

    private static BSplineCurve BoundaryWave(double height) =>
        new(3, [new(.2, .5, 0), new(.2 + .1 / 3, .5, height), new(.2 + .2 / 3, .5, -height), new(.3, .5, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
}
