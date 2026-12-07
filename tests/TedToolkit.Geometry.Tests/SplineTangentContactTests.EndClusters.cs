namespace TedToolkit.Geometry.Tests;

internal sealed partial class SplineTangentContactTests
{
    [Test]
    [Arguments("end-cluster-both-ends", 2)]
    [Arguments("end-cluster-untraced", 0)]
    [Arguments("end-cluster-one-witness", 1)]
    [Arguments("end-cluster-separated", 2)]
    public async Task Should_match_the_pinned_pending_start_list_after_boundary_end_cleanup(string name, int tracePointCount)
    {
        var native = (await ReadObservations())[name];
        var separated = name == "end-cluster-separated";
        var first = BoundaryPlane(separated ? (u, v) => new(.2 + .005 * u, v, 0) : (u, v) => new(u, v, 0));
        var second = separated
            ? new BSplineSurface(2, 1, [new(.2, 0, 0), new(.2, 1, 0), new(.2025, 0, 12e-6), new(.2025, 1, 12e-6),
                new(.205, 0, 0), new(.205, 1, 0)], [0, 0, 0, 1, 1, 1], [0, 0, 1, 1])
            : BoundaryPlane((u, v) => new(u, v, 0));
        var tangent = SplineBoundaryStartKind.TangentCurve;
        SplineBoundaryStart[] queue = separated ? [Candidate(1, 0, 0, tangent)] :
            [Candidate(.304, 0, 0, tangent), Candidate(.696, 1, 1, SplineBoundaryStartKind.Coincidence),
                Candidate(.303, 0, 0, SplineBoundaryStartKind.Crossing), Candidate(.45, 0, 0, tangent),
                Candidate(.302, 0, .02, tangent), Candidate(.7, 1, 1, tangent)];
        SurfaceIntersectionSample[] ends = tracePointCount < 2 ? [] : separated ? [At(0, 0, 0), At(0, 1, 1)] :
            [At(.3, 0, 0), At(.7, 1, 1)];

        var remaining = queue.Where(candidate =>
            !SurfaceIntersections.IsTracedBoundaryStartConsumed(first, Full, second, Full, candidate, ends, Tolerance)).ToArray();

        await Assert.That(remaining.Length).IsEqualTo((int)native[0]);
        for (var i = 0; i < remaining.Length; i++)
            await Assert.That(remaining[i].Sample.FirstParameters.X).IsEqualTo(native[i + 1]).Within(1e-12);

        SurfaceIntersectionSample At(double u, double v, double otherV) => new(first.Evaluate(u, v), new(u, v), new(u, otherV));
        SplineBoundaryStart Candidate(double u, double v, double otherV, SplineBoundaryStartKind kind) =>
            new(At(u, v, otherV), kind, 0);
    }

    [Test]
    public async Task Should_trace_both_tangent_visits_and_preserve_them_when_reconciling_existing_sections()
    {
        var folded = FoldedTangentSheet();
        var plane = Patch("plane", 0, 0, false);
        var left = FoldedTangentSeed(.25);
        var right = FoldedTangentSeed(.75);

        var single = SurfaceIntersections.FindSplineContactSections(folded, Full, plane, Full, [left]);
        var both = SurfaceIntersections.FindSplineContactSections(folded, Full, plane, Full, [left, right]);
        var refined = SurfaceIntersections.RefineSplineIntersectionContacts(folded, Full, plane, Full, single, [right]);

        await Assert.That(single.Curves.Length).IsEqualTo(1);
        foreach (var result in new[] { both, refined })
        {
            await Assert.That(result.Curves.Length).IsEqualTo(2);
            await Assert.That(result.Junctions.Length).IsEqualTo(0);
            var charts = result.Curves.ToArray().OrderBy(section => section.FirstParameters.Evaluate(section.Curve.DomainStart).X).ToArray();
            await Assert.That(charts[0].FirstParameters.Evaluate(charts[0].Curve.DomainStart).X).IsEqualTo(.25).Within(1e-8);
            await Assert.That(charts[1].FirstParameters.Evaluate(charts[1].Curve.DomainStart).X).IsEqualTo(.75).Within(1e-8);
            foreach (var section in charts)
            {
                await Assert.That(section.Kind).IsEqualTo(SplineSectionKind.Tangent);
                await AssertFittedLifts(folded, plane, Full, Full, section, closed: false);
            }
        }
        await Assert.That(refined.Curves.ToArray().Any(curve => ReferenceEquals(curve, single.Curves[0]))).IsTrue();
    }

    [Test]
    public async Task Should_preserve_a_contact_point_when_a_new_section_covers_only_the_other_uv_visit()
    {
        var folded = FoldedTangentSheet();
        var plane = Patch("plane", 0, 0, false);
        var left = FoldedTangentSeed(.25);
        var right = FoldedTangentSeed(.75);
        var existing = new SplineSurfaceIntersection([], [left, right], [], [], null);

        var result = SurfaceIntersections.RefineSplineIntersectionContacts(folded, Full, plane, Full, existing, [left]);

        await Assert.That(result.Curves.Length).IsEqualTo(1);
        await Assert.That(result.Points.ToArray()).IsEquivalentTo(new[] { right });
    }

    private static SurfaceIntersectionSample FoldedTangentSeed(double u) => new(new(.25, -1, 0), new(u, 0), new(.625, 0));

    private static BSplineSurface FoldedTangentSheet()
    {
        // x = (2u - 1)^2 and z = (x - 1/4)^2 in a quartic Bernstein basis.
        double[] square = [1, 0, -1d / 3, 0, 1];
        double[] fourth = [1, -1, 1, -1, 1];
        var controls = new Point3d[10];
        for (var i = 0; i < square.Length; i++)
        {
            var z = fourth[i] - .5 * square[i] + .0625;
            controls[2 * i] = new(square[i], -1, z);
            controls[2 * i + 1] = new(square[i], 1, z);
        }
        return new(4, 1, controls, [0, 0, 0, 0, 0, 1, 1, 1, 1, 1], [0, 0, 1, 1]);
    }
}
