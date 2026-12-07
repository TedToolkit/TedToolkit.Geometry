namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("boundary-entry-exit", true)]
    [Arguments("boundary-entry-owner-disabled", false)]
    [Arguments("boundary-two-shared-corners", true)]
    [Arguments("boundary-isolated-corner", true)]
    [Arguments("boundary-shared-edge", true)]
    [Arguments("boundary-tangent-edge-exit", true)]
    [Arguments("boundary-tangent-edge-entry", true)]
    [Arguments("boundary-short-edge", true)]
    public async Task Should_match_pinned_spline_boundary_starts_contacts_and_sections(string name, bool includeFirst)
    {
        var native = (await ReadObservations())[name];
        var floor = BoundaryPlane((u, v) => new(u, v, 0));
        var other = name switch
        {
            "boundary-two-shared-corners" => BoundaryPlane((u, v) => new(u, u, 2 * v - 1)),
            "boundary-isolated-corner" => BoundaryPlane((u, v) => new(1 + u, -u, 2 * v - 1)),
            "boundary-shared-edge" => BoundaryPlane((u, v) => new(0, u, 2 * v - 1)),
            "boundary-tangent-edge-exit" => ParabolicBoundary(1),
            "boundary-tangent-edge-entry" => ParabolicBoundary(-1),
            "boundary-short-edge" => BoundaryPlane((u, v) => new(0, .4 + .005 * u, 2 * v - 1)),
            _ => BoundaryPlane((u, v) => new(.4, 3 * u - 1, 2 * v - 1)),
        };

        var hit = SurfaceIntersections.FindSplineBoundaryIntersections(floor, Full, other, Full,
            includeFirstBoundary: includeFirst, includeSecondBoundary: name != "boundary-short-edge");

        await Assert.That(hit.StartPoints.Length).IsEqualTo((int)native[0]);
        await Assert.That(hit.TouchingPoints.Length).IsEqualTo((int)native[1]);
        await Assert.That(hit.Curves.Length).IsEqualTo((int)native[2]);
        var starts = hit.StartPoints.ToArray();
        var touches = hit.TouchingPoints.ToArray();
        var sections = hit.Curves.ToArray();
        var at = 3;
        foreach (var witnesses in new[] { starts, touches })
            for (var i = 0; i < witnesses.Length; i++, at += 7)
            {
                var expected = BoundaryWitness(native, at);
                await Assert.That(witnesses.Any(observed =>
                    observed.Point.OffsetFrom(expected.Point).Length <= Tolerance &&
                    observed.FirstParameters.DistanceTo(expected.FirstParameters) <= Tolerance &&
                    observed.SecondParameters.DistanceTo(expected.SecondParameters) <= Tolerance)).IsTrue();
            }
        foreach (var section in sections)
        {
            await Assert.That(section.FirstLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            await Assert.That(section.SecondLiftDeviationBound).IsLessThanOrEqualTo(Tolerance);
            for (var i = 0; i < 3; i++, at += 7)
            {
                var expected = BoundaryWitness(native, at);
                await Assert.That(sections.Any(candidate => CoversNativeWitness(candidate,
                    expected.Point, expected.FirstParameters, expected.SecondParameters))).IsTrue();
            }
        }
    }

    [Test]
    public async Task Should_trace_between_two_boundary_starts_inside_clipped_nonunit_windows()
    {
        var floor = BoundaryPlane((u, v) => new(u, v, 0)).Reparameterize(new(2, -5, 4, -3));
        var wall = BoundaryPlane((u, v) => new(.4, 3 * u - 1, 2 * v - 1)).Reparameterize(new(5, 7, 8, 9));
        var floorDomain = new Bounds2d(2.2, -4.5, 3.6, -3.5);
        var wallDomain = new Bounds2d(5.25, 7.5, 7.75, 8.5);
        var hit = SurfaceIntersections.FindSplineBoundaryIntersections(floor, floorDomain, wall, wallDomain);
        await Assert.That(hit.StartPoints.Length).IsEqualTo(2);
        var starts = hit.StartPoints.ToArray().OrderBy(point => point.Point.Y).ToArray();
        var from = starts[0];
        var to = starts[1];
        await Assert.That(from.FirstParameters.Y).IsEqualTo(floorDomain.V.Min);
        await Assert.That(to.FirstParameters.Y).IsEqualTo(floorDomain.V.Max);

        var trace = SurfaceIntersections.TraceSplineContact(floor, floorDomain, wall, wallDomain, from.FirstParameters, from.SecondParameters,
            new(0, 1, 0), SplineContactTraceMode.Crossing);
        await Assert.That(trace.End).IsEqualTo(SplineContactTraceEnd.Boundary);
        var end = trace.Samples.Span[^1].Sample;
        await Assert.That(end.Point.OffsetFrom(to.Point).Length).IsLessThanOrEqualTo(Tolerance);
        await Assert.That(end.FirstParameters.DistanceTo(to.FirstParameters)).IsLessThanOrEqualTo(1e-12);
        await Assert.That(end.SecondParameters.DistanceTo(to.SecondParameters)).IsLessThanOrEqualTo(1e-12);
        await Assert.That(SurfaceIntersections.TryFitSplineContactTrace(floor, floorDomain, wall, wallDomain,
            trace, SplineContactTraceMode.Crossing, out _)).IsTrue();
    }

    [Test]
    public async Task Should_respect_both_disabled_edges_and_cancellation()
    {
        var surface = BoundaryPlane((u, v) => new(u, v, 0));
        var hit = SurfaceIntersections.FindSplineBoundaryIntersections(surface, Full, surface, Full,
            includeFirstBoundary: false, includeSecondBoundary: false);
        await Assert.That(hit.StartPoints.Length + hit.TouchingPoints.Length + hit.Curves.Length).IsEqualTo(0);
        await Assert.That(() => SurfaceIntersections.FindSplineBoundaryIntersections(surface, Full, surface, Full,
            cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    private static SurfaceIntersectionSample BoundaryWitness(double[] row, int at) =>
        new(new(row[at], row[at + 1], row[at + 2]), new(row[at + 3], row[at + 4]), new(row[at + 5], row[at + 6]));

    private static BSplineSurface BoundaryPlane(Func<double, double, Point3d> mapping) =>
        new(1, 1, [mapping(0, 0), mapping(0, 1), mapping(1, 0), mapping(1, 1)], [0, 0, 1, 1], [0, 0, 1, 1]);

    private static BSplineSurface ParabolicBoundary(double sign)
    {
        var a = sign * .25;
        return new(2, 1, [new(0, 0, a), new(0, 1, 1 + a), new(.5, 0, -a), new(.5, 1, 1 - a),
            new(1, 0, a), new(1, 1, 1 + a)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1]);
    }
}
