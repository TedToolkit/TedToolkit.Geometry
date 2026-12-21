namespace TedToolkit.Geometry.Tests;

internal sealed class BooleanCommonGridCoincidenceTests
{
    private static readonly SurfaceIntersections.BooleanSplineAffineMap Identity = new(false, false, false);

    [Test]
    public async Task Should_stop_native_boolean_exact_work_at_the_first_unequal_cell()
    {
        // Native near_identical_many_span_sheets_stop_at_the_first_unequal_cell: bypass the
        // raw witness to exercise the exact grid, including its separate 320-piece reservation.
        var a = Sheet(40, 0);
        var near = Sheet(40, 1e-9);
        var rejected = SurfaceIntersections.CertifyBooleanCommonGrid(a, near, singleMap: Identity, useRawWitness: false);
        await Assert.That(rejected.Map.HasValue).IsFalse();
        await Assert.That(rejected.DecompositionWork).IsEqualTo(320);
        await Assert.That(rejected.RestrictionWork).IsEqualTo(1);

        var limited = SurfaceIntersections.CertifyBooleanCommonGrid(a, near, workLimit: 321, useRawWitness: false);
        await Assert.That(limited.Map.HasValue).IsFalse();
        await Assert.That(limited.WorkSpent).IsEqualTo(321);
        await Assert.That(limited.RestrictionWork).IsEqualTo(1);
    }

    [Test]
    public async Task Should_share_the_decomposition_and_cell_budget_for_the_boolean_question()
    {
        // Native only_the_boolean_question_has_a_work_limit: disable both structural and raw
        // shortcuts to exercise 40 x 4 exact cells and 160 decomposition pieces per net.
        var a = Sheet(40, 0);
        var b = Sheet(40, 0);
        var limited = SurfaceIntersections.CertifyBooleanCommonGrid(a, b, workLimit: 100,
            singleMap: Identity, useRawWitness: false);
        await Assert.That(limited.Map.HasValue).IsFalse();
        await Assert.That(limited.WorkSpent).IsEqualTo(0);

        var partiallyChecked = SurfaceIntersections.CertifyBooleanCommonGrid(a, b, workLimit: 330,
            singleMap: Identity, useRawWitness: false);
        await Assert.That(partiallyChecked.Map.HasValue).IsFalse();
        await Assert.That(partiallyChecked.DecompositionWork).IsEqualTo(320);
        await Assert.That(partiallyChecked.RestrictionWork).IsEqualTo(10);

        var ample = SurfaceIntersections.CertifyBooleanCommonGrid(a, b, singleMap: Identity, useRawWitness: false);
        await Assert.That(ample.Map.HasValue).IsTrue();
        await Assert.That(ample.Map.GetValueOrDefault()).IsEqualTo(Identity);
        await Assert.That(ample.DecompositionWork).IsEqualTo(320);
        await Assert.That(ample.RestrictionWork).IsEqualTo(160);
        await Assert.That(() => SurfaceIntersections.CertifyBooleanCommonGrid(a, b, new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_use_the_extended_raw_witness_before_large_exact_loft_decomposition()
    {
        // On these 400 x 4 regular spans the first four probes lie on a knot. Preserve the
        // exact corners so the fifth, non-dyadic interior point must disprove the map.
        var a = Sheet(400, 0);
        var near = Sheet(400, 1e-9, preserveCorners: true);
        var proof = SurfaceIntersections.CertifyBooleanCommonGrid(a, near, singleMap: Identity);
        await Assert.That(proof.Map.HasValue).IsFalse();
        await Assert.That(proof.CornerRejections).IsEqualTo(0);
        await Assert.That(proof.RawPointRejections).IsEqualTo(1);
        await Assert.That(proof.WorkSpent).IsEqualTo(0);

        // A net beyond the new Boolean witness bound cannot take that shortcut.
        var large = Sheet(16_384, 0);
        var another = Sheet(16_384, 1e-9, preserveCorners: true);
        var capped = SurfaceIntersections.CertifyBooleanCommonGrid(large, another, workLimit: 100, singleMap: Identity);
        await Assert.That(capped.Map.HasValue).IsFalse();
        await Assert.That(capped.RawPointRejections).IsEqualTo(0);
        await Assert.That(capped.WorkSpent).IsEqualTo(0);
    }

    [Test]
    public async Task Should_not_certify_identity_from_equal_raw_probes_outside_a_local_bump()
    {
        var u = new[] { 0d, 0d }.Concat(Enumerable.Range(1, 15).Select(i => i / 16d)).Concat([1d, 1d]).ToArray();
        Point3d[] points = new Point3d[17 * 2];
        for (var i = 0; i <= 16; i++)
            for (var j = 0; j < 2; j++)
                points[2 * i + j] = new(i, j, i * j);
        var a = new BSplineSurface(1, 1, points, u, [0, 0, 1, 1]);
        points[2] = new(1, 0, .001);
        var b = new BSplineSurface(1, 1, points, u, [0, 0, 1, 1]);
        var proof = SurfaceIntersections.CertifyBooleanCommonGrid(a, b, singleMap: Identity);
        await Assert.That(proof.Map.HasValue).IsFalse();
        await Assert.That(proof.CornerRejections).IsEqualTo(0);
        await Assert.That(proof.RawPointRejections).IsEqualTo(0);
        await Assert.That(proof.DecompositionWork).IsEqualTo(32);
        await Assert.That(proof.RestrictionWork).IsEqualTo(1);
    }

    [Test]
    [Arguments(-600)]
    [Arguments(0)]
    [Arguments(600)]
    public async Task Should_prove_exact_rational_identity_across_different_knots_degrees_and_chart_orientation(int gaugePower)
    {
        // The first surface is the tensor product of a weighted linear 0..3 span on each
        // axis. Inserting the midpoint in U gives Cartesian controls 0,2,3 and weights
        // 1,1.5,2 exactly. Elevating V gives those same controls and weights exactly.
        var a = RationalPatch(1, 1, [0d, 0d, 1d, 1d], [0d, 0d, 1d, 1d],
            [0d, 3d], [0d, 3d], [1d, 2d], [1d, 2d]);
        var refined = RationalPatch(1, 2, [0d, 0d, .5, 1d, 1d], [0d, 0d, 0d, 1d, 1d, 1d],
            [0d, 2d, 3d], [0d, 2d, 3d], [1d, 1.5, 2d], [1d, 1.5, 2d]);
        var recharted = refined.SwapUV().ReverseU().Reparameterize(new(-2, 10, 2, 14));
        var b = new BSplineSurface(recharted.DegreeU, recharted.DegreeV, recharted.ControlPoints,
            recharted.KnotsU, recharted.KnotsV, recharted.Weights.ToArray().Select(w => Math.ScaleB(w, gaugePower)).ToArray());

        await Assert.That(SurfaceIntersections.CertifyBooleanAffineSplineCharts(a, b).Map.HasValue).IsFalse();
        var exact = SurfaceIntersections.CertifyBooleanCommonGrid(a, b);
        await Assert.That(exact.Map.HasValue).IsTrue();
        await Assert.That(exact.DecompositionWork).IsEqualTo(3);
        await Assert.That(exact.RestrictionWork).IsEqualTo(2);

        // The caller receives the actual exact affine chart relation for its trim curves.
        var charts = SurfaceIntersections.ReadBooleanAffineSplineTrimCharts(a, b, default);
        await Assert.That(charts.HasValue).IsTrue();
        var uv = new BSplineCurve(1, [new(.125, .25, 0), new(.875, .75, 0)], [2, 2, 5, 5]);
        var moved = charts.GetValueOrDefault().FirstToSecond(uv, default).Single().Target;
        foreach (var t in new[] { 2d, 3.5, 5d })
        {
            var p = uv.Evaluate(t);
            var q = moved.Evaluate(t);
            await Assert.That(a.Evaluate(p.X, p.Y).OffsetFrom(b.Evaluate(q.X, q.Y)).Length).IsLessThan(1e-10);
        }
    }

    [Test]
    public async Task Should_transfer_the_exact_refined_chart_through_boolean_face_pair_preparation()
    {
        var a = RationalPatch(1, 1, [0d, 0d, 1d, 1d], [0d, 0d, 1d, 1d],
            [0d, 3d], [0d, 3d], [1d, 2d], [1d, 2d]);
        var b = RationalPatch(1, 2, [0d, 0d, .5, 1d, 1d], [0d, 0d, 0d, 1d, 1d, 1d],
            [0d, 2d, 3d], [0d, 2d, 3d], [1d, 1.5, 2d], [1d, 1.5, 2d]);
        const double tolerance = 1e-5;
        var first = BrepPrimitives.CreateSurfaceSheet(a, tolerance: tolerance);
        var second = BrepPrimitives.CreateSurfaceSheet(b, tolerance: tolerance);
        var graph = new ProtoTopologyManager(.01, tolerance);
        var hit = graph.IntersectFacePair((first, new(0)), (second, new(0)), tolerance);
        await Assert.That(hit.CoincidentFace.HasValue).IsTrue();
        await Assert.That(hit.Edges.Length).IsGreaterThan(0);
    }

    private static BSplineSurface RationalPatch(int degreeU, int degreeV, double[] uKnots, double[] vKnots,
        double[] x, double[] y, double[] weightsU, double[] weightsV)
    {
        var points = new Point3d[x.Length * y.Length];
        var weights = new double[points.Length];
        for (var i = 0; i < x.Length; i++)
            for (var j = 0; j < y.Length; j++)
            {
                var index = i * y.Length + j;
                points[index] = new(x[i], y[j], x[i] * y[j]);
                weights[index] = weightsU[i] * weightsV[j];
            }
        return new(degreeU, degreeV, points, uKnots, vKnots, weights);
    }

    private static BSplineSurface Sheet(int spans, double epsilon, bool preserveCorners = false)
    {
        var points = new Point3d[(spans + 3) * 7];
        for (var i = 0; i < spans + 3; i++)
            for (var j = 0; j < 7; j++)
            {
                var x = (double)i;
                var y = (double)j;
                var z = .3 * x - .004 * x * x + .1 * y * y;
                var corner = preserveCorners && (i == 0 || i == spans + 2) && (j == 0 || j == 6);
                points[i * 7 + j] = new(x, y, corner ? z : z + epsilon * (1 + x + y) / 3);
            }
        return new(3, 3, points, Clamped(spans), Clamped(4));

        static double[] Clamped(int count) => new[] { 0d, 0d, 0d, 0d }
            .Concat(Enumerable.Range(1, count - 1).Select(i => i / (double)count)).Concat([1d, 1d, 1d, 1d]).ToArray();
    }
}
