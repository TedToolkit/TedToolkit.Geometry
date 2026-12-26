namespace TedToolkit.Geometry.Tests;

internal sealed class SearchSplinePatchSetsTests
{
    private const double Tolerance = 1e-6;

    /// <summary>Verifies exact and implicit pair counts when the regular search budget is zero.</summary>
    [Test]
    [Arguments("patch-set-open", 4)]
    [Arguments("patch-set-circle", 4)]
    [Arguments("patch-set-touch-dedup", 4)]
    [Arguments("patch-set-tiny-loop", 1)]
    [Arguments("patch-set-arc-dedup", 2)]
    [Arguments("patch-set-empty", 0)]
    public async Task Should_match_reference_work_counts_for_resolved_patch_sets(string name, long candidates)
    {
        var observations = await SplineImplicitFieldTests.ReadObservations();
        var expected = observations[name];
        var nativeCounts = observations[name + "-stats"];
        var (first, second) = TryIntersectSplinePatchSetsTests.Input(name);
        var outcome = SurfaceIntersections.SearchSplinePatchSets(first, second, Tolerance, maximumCellPairs: 0);
        await Assert.That(outcome.Failure).IsNull();
        var intersection = outcome.Intersection!;
        var counts = outcome.Statistics;
        await Assert.That(intersection.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(intersection.Points.Length).IsEqualTo((int)expected[1]);
        await CheckCommonCounts(counts, nativeCounts);
        await Assert.That(counts.VisitedCellPairs).IsEqualTo((long)nativeCounts[3]);
        await Assert.That(counts.TracedRegularCells).IsEqualTo((long)nativeCounts[4]);
        await Assert.That(counts.ArcsBeforeAssembly).IsEqualTo((long)nativeCounts[5]);
        await Assert.That(counts.CandidatePatchPairs).IsEqualTo(candidates);
        await Assert.That(counts.FittedPiecesBeforeAssembly).IsGreaterThanOrEqualTo(intersection.Curves.Length);
        if (name == "patch-set-arc-dedup")
            await Assert.That(counts.FittedPiecesBeforeAssembly).IsEqualTo(2);
    }

    /// <summary>Verifies that the regular search measures candidates, refinements, leaves, and emitted arcs.</summary>
    [Test]
    [Arguments("patch-search-regular", 0)]
    [Arguments("patch-search-apart", 3)]
    public async Task Should_count_visited_cells_only_when_a_regular_root_pair_is_examined(string name, double shift)
    {
        var observations = await SplineImplicitFieldTests.ReadObservations();
        var outcome = SurfaceIntersections.SearchSplinePatchSets([Generic(0, 0)], [Generic(shift, .8)], Tolerance);
        var expected = observations[name];
        var nativeCounts = observations[name + "-stats"];
        var visited = outcome.Statistics;
        await Assert.That(outcome.Failure).IsNull();
        await Assert.That(outcome.Intersection!.Curves.Length).IsEqualTo((int)expected[0]);
        await Assert.That(outcome.Intersection.Points.Length).IsEqualTo((int)expected[1]);
        await CheckCommonCounts(visited, nativeCounts);
        await Assert.That(visited.VisitedCellPairs > 0).IsEqualTo(nativeCounts[3] > 0);
        await Assert.That(visited.TracedRegularCells > 0).IsEqualTo(nativeCounts[4] > 0);
        await Assert.That(visited.ArcsBeforeAssembly > 0).IsEqualTo(nativeCounts[5] > 0);
        await Assert.That(visited.VisitedCellPairs).IsGreaterThanOrEqualTo(visited.CandidateCellPairs);
        await Assert.That(visited.VisitedCellPairs).IsGreaterThanOrEqualTo(visited.TracedRegularCells);
    }

    /// <summary>Verifies that exhausted budget and an unresolved contact describe different failures with valid locations.</summary>
    [Test]
    [Arguments("patch-search-budget", 0L, SplinePatchSearchFailureKind.CellPairBudgetExceeded)]
    [Arguments("patch-search-unresolved", 100000L, SplinePatchSearchFailureKind.UnresolvedCell)]
    public async Task Should_distinguish_budget_refusal_from_a_geometrically_unresolved_contact(
        string name, long budget, SplinePatchSearchFailureKind kind)
    {
        var native = (await SplineImplicitFieldTests.ReadObservations())[name];
        var outcome = SurfaceIntersections.SearchSplinePatchSets([FlatPlane()], [FlatContact()], Tolerance, budget, minimumCellSize: 32);
        await Assert.That(native[0]).IsEqualTo(1);
        await Assert.That(native[1] == 1).IsEqualTo(kind == SplinePatchSearchFailureKind.CellPairBudgetExceeded);
        await Assert.That(outcome.Intersection).IsNull();
        await Assert.That(outcome.Failure.HasValue).IsTrue();
        var failure = outcome.Failure!.Value;
        await Assert.That(failure.Kind).IsEqualTo(kind);
        await Assert.That(failure.FirstPatch).IsEqualTo(0);
        await Assert.That(failure.SecondPatch).IsEqualTo(0);
        await Assert.That(failure.Location.HasValue).IsTrue();
        var point = failure.Location!.Value;
        await Assert.That(point.IsFinite).IsTrue();
        await Assert.That(point.OffsetFrom(new(native[2], native[3], native[4])).Length).IsLessThanOrEqualTo(1e-13);
        if (budget == 0)
            await Assert.That(outcome.Statistics.VisitedCellPairs).IsEqualTo(0);
        else
            await Assert.That(outcome.Statistics.VisitedCellPairs).IsEqualTo(1);
        await Assert.That(outcome.Statistics.CandidatePatchPairs).IsEqualTo(1);
    }

    /// <summary>Verifies that the fine search conservatively refuses the flat contact when the normal cones do not establish transversality.</summary>
    [Test]
    public async Task Should_report_a_boundary_solve_failure_after_finer_subdivision()
    {
        var result = SurfaceIntersections.SearchSplinePatchSets([FlatPlane()], [FlatContact()], Tolerance);
        await Assert.That(result.Intersection).IsNull();
        // The pinned SSI loop_free test requires the sum of the normal cone angles plus 1e-9
        // to be smaller than the angle between their axes. The formerly rounded cones allowed a
        // boundary attempt at this sixth-order contact. The outward source cones cannot establish
        // that condition on the unresolved cell, so the boundary solver has not failed.
        await Assert.That(result.Failure!.Value.Kind).IsEqualTo(SplinePatchSearchFailureKind.UnresolvedCell);
        await Assert.That(result.Failure.Value.Location.HasValue).IsTrue();
        await Assert.That(result.Failure.Value.Location!.Value.IsFinite).IsTrue();
        await Assert.That(result.Statistics.VisitedCellPairs).IsGreaterThan(1);
    }

    /// <summary>Verifies that the cell budget is shared across patch pairs and reports the actual pair that consumes it.</summary>
    [Test]
    public async Task Should_apply_one_budget_to_the_complete_collection()
    {
        var first = Generic(0, 0);
        var second = Generic(0, .8);
        var onePair = SurfaceIntersections.SearchSplinePatchSets([first], [second], Tolerance);
        await Assert.That(onePair.Failure).IsNull();
        var budget = onePair.Statistics.VisitedCellPairs;
        await Assert.That(budget).IsGreaterThan(0);
        var result = SurfaceIntersections.SearchSplinePatchSets([first, Generic(3, 0)], [second, Generic(3, .8)], Tolerance, budget);
        await Assert.That(result.Failure.HasValue).IsTrue();
        await Assert.That(result.Failure!.Value.Kind).IsEqualTo(SplinePatchSearchFailureKind.CellPairBudgetExceeded);
        await Assert.That(result.Failure.Value.FirstPatch).IsEqualTo(1);
        await Assert.That(result.Failure.Value.SecondPatch).IsEqualTo(1);
        await Assert.That(result.Intersection).IsNull();
        await Assert.That(result.Statistics.VisitedCellPairs).IsEqualTo(budget);
        await Assert.That(result.Statistics.CandidatePatchPairs).IsEqualTo(2);
        await Assert.That(result.Statistics.FittedPiecesBeforeAssembly).IsGreaterThan(0);
    }

    /// <summary>Verifies rejection of invalid search parameters and cancellation independently of geometry.</summary>
    [Test]
    public async Task Should_reject_negative_budgets_and_observe_cancellation()
    {
        await Assert.That(() => SurfaceIntersections.SearchSplinePatchSets([], [], Tolerance, maximumCellPairs: -1))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceIntersections.SearchSplinePatchSets([], [], Tolerance, minimumCellSize: 0))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => SurfaceIntersections.SearchSplinePatchSets([], [], Tolerance, cancellationToken: new(true)))
            .Throws<OperationCanceledException>();
    }

    private static async Task CheckCommonCounts(SplinePatchSearchStatistics counts, double[] native)
    {
        await Assert.That(counts.FirstBezierCells).IsEqualTo((long)native[0]);
        await Assert.That(counts.SecondBezierCells).IsEqualTo((long)native[1]);
        await Assert.That(counts.CandidateCellPairs).IsEqualTo((long)native[2]);
    }

    private static PreparedSplineIntersectionPatch Generic(double shift, double skew)
    {
        var points = new Point3d[16];
        var weights = new double[16];
        for (var i = 0; i < 4; i++)
        for (var j = 0; j < 4; j++)
        {
            var u = i / 3d;
            var v = j / 3d;
            var at = 4 * i + j;
            points[at] = new(shift + u + .025 * ((7 * i + 3 * j + i * j) % 5),
                v + .02 * ((3 * i + 5 * j + 2 * i * j) % 7),
                .2 * u * u + .07 * v * v + .027 * ((8 * i + 4 * j + 3 * i * j) % 7) + skew * (u - .46));
            weights[at] = .65 + .077 * ((5 * i + 7 * j + 3 * i * j) % 13);
        }
        double[] knots = [0, 0, 0, 0, 1, 1, 1, 1];
        return SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(3, 3, points, knots, knots, weights));
    }

    private static PreparedSplineIntersectionPatch FlatContact()
    {
        var points = new Point3d[49];
        for (var i = 0; i <= 6; i++)
        for (var j = 0; j <= 6; j++)
            points[7 * i + j] = new(i / 6d, j / 6d, 64 * (Power(i, .37) + Power(j, .64)));
        double[] knots = [0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1, 1];
        return SurfaceIntersections.PrepareSplineIntersectionPatch(new BSplineSurface(6, 6, points, knots, knots));

        static double Power(int index, double center) => Math.Pow(-center, 6 - index) * Math.Pow(1 - center, index);
    }

    private static PreparedSplineIntersectionPatch FlatPlane() =>
        SurfaceIntersections.PrepareAnalyticIntersectionPatch(new(default, new(1, 0, 0), new(0, 1, 0)), new(-1, -2, 2, 2));
}
