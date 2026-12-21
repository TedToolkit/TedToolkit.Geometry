namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanSplineCoincidenceParityTests
{
    [Test]
    [Arguments(40)]
    [Arguments(400)]
    public async Task Should_disprove_independently_built_near_identical_lofts_at_their_raw_corners(int spans)
    {
        // Native near_identical_many_span_sheets_stop_at_the_first_unequal_cell (#32774).
        // The same-knot structural witness can decline even sooner, before any exact cell construction.
        var a = Sheet(spans, 0);
        var b = Sheet(spans, 1e-9);
        var proof = SurfaceIntersections.CertifyBooleanAffineSplineCharts(a, b);
        await Assert.That(proof.Map.HasValue).IsFalse();
        await Assert.That(proof.WorkSpent).IsGreaterThan(0);
        await Assert.That(proof.WorkSpent).IsLessThanOrEqualTo(8);
        await Assert.That(SurfaceIntersections.ReadBooleanAffineSplineTrimCharts(a, b, default).HasValue).IsFalse();
    }

    [Test]
    public async Task Should_limit_the_boolean_only_affine_proof_and_honor_cancellation()
    {
        var a = Sheet(40, 0);
        var b = Sheet(40, 0);
        var limited = SurfaceIntersections.CertifyBooleanAffineSplineCharts(a, b, workLimit: 100);
        await Assert.That(limited.Map.HasValue).IsFalse();
        await Assert.That(limited.WorkSpent).IsEqualTo(100);

        var ample = SurfaceIntersections.CertifyBooleanAffineSplineCharts(a, b);
        await Assert.That(ample.Map.HasValue).IsTrue();
        await Assert.That(ample.WorkSpent).IsGreaterThan(100);
        await Assert.That(ample.WorkSpent).IsLessThanOrEqualTo(16_384);
        await Assert.That(ample.Map.GetValueOrDefault()).IsEqualTo(new SurfaceIntersections.BooleanSplineAffineMap(false, false, false));
        await Assert.That(() => SurfaceIntersections.CertifyBooleanAffineSplineCharts(a, b, new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_certify_only_exact_affine_knots_and_proportional_rational_weights()
    {
        var polynomial = Sheet(4, 0);
        var weights = Enumerable.Range(0, polynomial.ControlPoints.Length).Select(i => Math.ScaleB(1d, i % 3)).ToArray();
        var a = new BSplineSurface(polynomial.DegreeU, polynomial.DegreeV, polynomial.ControlPoints,
            polynomial.KnotsU, polynomial.KnotsV, weights);
        var recharted = a.SwapUV().ReverseU().Reparameterize(new(-2, 10, 2, 14));
        var scaled = recharted.Weights.ToArray().Select(w => w * 8).ToArray();
        var b = new BSplineSurface(recharted.DegreeU, recharted.DegreeV, recharted.ControlPoints,
            recharted.KnotsU, recharted.KnotsV, scaled);

        var charts = SurfaceIntersections.ReadBooleanAffineSplineTrimCharts(a, b, default);
        await Assert.That(charts.HasValue).IsTrue();
        var uv = new BSplineCurve(1, [new(.125, .25, 0), new(.875, .75, 0)], [2, 2, 5, 5]);
        var mapped = charts.GetValueOrDefault().FirstToSecond(uv, default).Single().Target;
        foreach (var t in new[] { 2d, 3.5, 5 })
        {
            var first = uv.Evaluate(t);
            var second = mapped.Evaluate(t);
            await Assert.That(a.Evaluate(first.X, first.Y).OffsetFrom(b.Evaluate(second.X, second.Y)).Length).IsLessThan(1e-10);
        }

        // Change only an interior rational weight, by one representable increment.
        // This cannot be treated as mathematically identical after floating normalization.
        scaled[scaled.Length / 2] = Math.BitIncrement(scaled[scaled.Length / 2]);
        var different = new BSplineSurface(recharted.DegreeU, recharted.DegreeV, recharted.ControlPoints,
            recharted.KnotsU, recharted.KnotsV, scaled);
        await Assert.That(SurfaceIntersections.ReadBooleanAffineSplineTrimCharts(a, different, default).HasValue).IsFalse();

        // Distinct normalized interior knot positions decline the structural proof;
        // other native exact common-grid proofs still need their own migration.
        var knots = recharted.KnotsU.ToArray();
        knots[4] = Math.BitIncrement(knots[4]);
        var differentKnots = new BSplineSurface(recharted.DegreeU, recharted.DegreeV, recharted.ControlPoints,
            knots, recharted.KnotsV, recharted.Weights);
        await Assert.That(SurfaceIntersections.ReadBooleanAffineSplineTrimCharts(a, differentKnots, default).HasValue).IsFalse();
    }

    [Test]
    public async Task Should_transfer_coincident_boundaries_through_the_actual_boolean_face_pair_path()
    {
        const double tolerance = 1e-5;
        var first = new BSplineSurface(2, 2,
            [new(-2, -1, 0), new(-2, 0, 1), new(-2, 1, 0),
                new(0, -1, 1), new(0, 0, 2), new(0, 1, 1),
                new(2, -1, 0), new(2, 0, 1), new(2, 1, 0)],
            [0, 0, 0, 1, 1, 1], [0, 0, 0, 1, 1, 1]);
        var recharted = first.ReverseU().SwapUV().Reparameterize(new(-2, 10, 2, 14));
        var second = new BSplineSurface(2, 2, recharted.ControlPoints, recharted.KnotsU, recharted.KnotsV,
            Enumerable.Repeat(8d, recharted.ControlPoints.Length).ToArray());
        var a = BrepPrimitives.CreateSurfaceSheet(first, tolerance: tolerance);
        var b = BrepPrimitives.CreateSurfaceSheet(second, tolerance: tolerance);
        var graph = new ProtoTopologyManager(.01, tolerance);
        var result = graph.IntersectFacePair((a, new(0)), (b, new(0)), tolerance);
        await Assert.That(result.CoincidentFace.HasValue).IsTrue();
        await Assert.That(result.Edges.Length).IsGreaterThan(0);
    }

    private static BSplineSurface Sheet(int spans, double epsilon)
    {
        var points = new Point3d[(spans + 3) * 7];
        for (var i = 0; i < spans + 3; i++)
            for (var j = 0; j < 7; j++)
            {
                var x = (double)i;
                var y = (double)j;
                var z = .3 * x - .004 * x * x + .1 * y * y;
                points[i * 7 + j] = new(x, y, z + epsilon * (1 + x + y) / 3);
            }
        return new(3, 3, points, Clamped(spans), Clamped(4));

        static double[] Clamped(int count) => new[] { 0d, 0d, 0d, 0d }
            .Concat(Enumerable.Range(1, count - 1).Select(i => i / (double)count)).Concat([1d, 1d, 1d, 1d]).ToArray();
    }
}
