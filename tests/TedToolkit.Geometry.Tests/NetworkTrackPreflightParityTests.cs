namespace TedToolkit.Geometry.Tests;

// solidcore-kernel/src/nurbs/network.rs::Track::new, Piece::new and fit_failed.
// Public single-span counterpart of a_failed_spline_space_fit_is_refused_with_its_reason.
internal sealed class NetworkTrackPreflightParityTests
{
    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_name_the_authored_section_before_the_sections_are_reoriented(bool alongU)
    {
        BoundaryNetworkCurve[] sections = [Line(), Turn(1d / 256)];
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(
            alongU ? sections : [], alongU ? [] : sections, 1e-10, 1e-5)).Throws<GordonNetworkException>())!;
        await CheckFailure(error, alongU, 1);
    }

    [Test]
    public async Task Should_visit_each_family_in_input_order_before_matching_the_crossings()
    {
        var turn = Turn(1d / 256);
        BoundaryNetworkCurve[] family = [Line(), turn];
        var first = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(family, [turn, Line()],
            1e-10, 1e-5)).Throws<GordonNetworkException>())!;
        await CheckFailure(first, alongU: true, index: 1);

        var second = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([Line(), Line(1)], family,
            1e-10, 1e-5)).Throws<GordonNetworkException>())!;
        await CheckFailure(second, alongU: false, index: 1);
    }

    [Test]
    public async Task Should_retain_a_resolvable_last_chord_and_preserve_validation_and_cancellation()
    {
        // Increasing the height at the far end separates the last two
        // stations enough for the same confluent cubic system to factor.
        var sections = new[] { Line(), Turn(1d / 16) };
        var fit = BSplineSurface.CreateBoundaryNetworkSurface(sections, [], 1e-10, 1e-5);
        await Assert.That(fit.DeviationBound).IsLessThanOrEqualTo(1e-5);
        var singular = new[] { Line(), Turn(1d / 256) };
        await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(singular, [], 0, 1e-5))
            .Throws<ArgumentOutOfRangeException>();
        await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(singular, [], 1e-10, 1e-5, new(true)))
            .Throws<OperationCanceledException>();
    }

    [Test]
    [Arguments(true)]
    [Arguments(false)]
    public async Task Should_split_the_global_table_at_an_authored_join_or_a_full_curve_joint(bool authored)
    {
        var turn = JoinedTurn(1d / 256, authored);
        await Assert.That(turn.JointParameters.Length).IsEqualTo(1);
        await Assert.That(turn.JointParameters[0]).IsEqualTo(.5).Within(1e-12);
        // Each half has 128 uniform cells, not a fresh 256-cell table.
        var tail = turn.Spline.Evaluate(turn.JointParameters[0]);
        var near = turn.Spline.Evaluate(127d / 256);
        await Assert.That(near.X).IsEqualTo(tail.X).Within(1e-12);
        await Assert.That(near.Y - tail.Y).IsEqualTo(1d / (256 * 16384)).Within(1e-14);

        BoundaryNetworkCurve[] sections = [Line(), Line(1), turn];
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface([], sections,
            1e-10, 1e-5)).Throws<GordonNetworkException>())!;
        await CheckFailure(error, alongU: false, index: 2);

        // Only increasing Y resolves the last span of the first piece.
        // The next singular authored curve must then own the refusal.
        var resolved = JoinedTurn(1d / 8, authored);
        var next = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(
            [resolved, turn], [], 1e-10, 1e-5)).Throws<GordonNetworkException>())!;
        await CheckFailure(next, alongU: true, index: 1);
    }

    [Test]
    public async Task Should_keep_the_joint_beside_either_end_instead_of_a_tiny_polynomial_cell()
    {
        // The tiny line is representable in model space. A station at both
        // its endpoints would give a cubic endpoint row of scale > 1e13.
        var tiny = Math.ScaleB(1d, -12);
        var large = Math.ScaleB(1d, 32);
        var a = new Point3d(0, tiny, 0);
        var b = new Point3d(large, 0, 0);
        var left = BoundaryNetworkCurve.FromChain([Segment(a, default), Segment(default, b)]);
        var right = BoundaryNetworkCurve.FromChain([Segment(b, default), Segment(default, a)]);
        await Assert.That(left.JointParameters[0]).IsLessThan(1e-9);
        await Assert.That(1 - right.JointParameters[0]).IsLessThan(1e-9);
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(
            [left, right, Turn(1d / 256)], [], 1e-10, 1e-5)).Throws<GordonNetworkException>())!;
        await CheckFailure(error, alongU: true, index: 2);
    }

    [Test]
    public async Task Should_retain_both_close_interior_joints_on_the_whole_track_clock()
    {
        var run = Math.ScaleB(1d, 25);
        var rise = Math.ScaleB(1d, -18);
        var corner = new Point3d(0, rise, 0);
        var chain = BoundaryNetworkCurve.FromChain(
            [Segment(new(-run, 0, 0), default), Segment(default, corner), Segment(corner, new(run, rise, 0))]);
        await Assert.That(chain.JointParameters.Length).IsEqualTo(2);
        var a = chain.JointParameters[0];
        var b = chain.JointParameters[1];
        await Assert.That(a).IsLessThan(.5);
        await Assert.That(b).IsGreaterThan(.5);
        await Assert.That(b - a).IsEqualTo(Math.ScaleB(1d, -44)).Within(2e-16);
        await Assert.That(chain.Spline.Evaluate(b).Y - chain.Spline.Evaluate(a).Y).IsEqualTo(rise).Within(1e-12);

        // The shared clock leaves the middle piece two sites and both
        // slopes. Its cubic endpoint rows scale as 3/(b-a), so the scaled
        // LU threshold exceeds 5. A piecewise reset to [0,1] would pass.
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(
            [Line(), chain], [], 1e-10, 1e-5)).Throws<GordonNetworkException>())!;
        await CheckFailure(error, alongU: true, index: 1);
    }

    [Test]
    public async Task Should_retain_the_authored_chain_budget_and_cancel_before_the_track_fit()
    {
        var pieces = new SurfaceBoundaryEdge[1001];
        for (var i = 0; i < pieces.Length; i++)
            pieces[i] = Segment(new(i, 0, 0), new(i + 1, 0, 0));
        await Assert.That(() => BoundaryNetworkCurve.FromChain(pieces)).Throws<ArgumentException>();
        var chain = BoundaryNetworkCurve.FromChain(pieces.AsSpan(0, 1000));
        await Assert.That(chain.JointParameters.Length).IsEqualTo(999);
        var family = new[] { chain, Turn(1d / 256) };
        await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(family, [], 1e-10, 1e-5, new(true)))
            .Throws<OperationCanceledException>();
        var error = (await Assert.That(() => BSplineSurface.CreateBoundaryNetworkSurface(family, [],
            1e-10, 1e-5)).Throws<GordonNetworkException>())!;
        await CheckFailure(error, alongU: true, index: 1);
    }

    private static SurfaceBoundaryEdge Segment(Point3d a, Point3d b) =>
        new(new LineSegment3d(a, b), new(0, 1));

    private static BoundaryNetworkCurve JoinedTurn(double height, bool authored)
    {
        // Equal-length spans meet at parameter .5 after the chain is assembled.
        // On the first span x = s(128s - 1), y = height s², s = 1 - 2t.
        Point3d[] net = [new(127, height, 10), new(-.5, 0, 10), new(0, 0, 10),
            new(.5, 0, 10), new(-127, -height, 10)];
        if (!authored)
        {
            var both = new BSplineCurve(2, net, [0, 0, 0, .5, .5, 1, 1, 1]);
            return BoundaryNetworkCurve.FromChain([new(both, new(0, 1))]);
        }

        double[] knots = [0, 0, 0, 1, 1, 1];
        var first = new BSplineCurve(2, net[..3], knots);
        var second = new BSplineCurve(2, net[2..], knots);
        return BoundaryNetworkCurve.FromChain([new(first, new(0, 1)), new(second, new(0, 1))]);
    }

    private static async Task CheckFailure(GordonNetworkException error, bool alongU, int index)
    {
        await Assert.That(error.Reason).IsEqualTo(GordonNetworkFailure.FitFailed);
        await Assert.That(error.FitFailure.GetValueOrDefault()).IsEqualTo(GordonFitFailure.Singular);
        await Assert.That(error.FitFailure.HasValue).IsTrue();
        await Assert.That(error.IsCrossTangentFit).IsFalse();
        var curve = alongU ? error.UCurveIndex : error.VCurveIndex;
        await Assert.That(curve.HasValue).IsTrue();
        await Assert.That(curve.GetValueOrDefault()).IsEqualTo(index);
        await Assert.That(alongU ? error.VCurveIndex : error.UCurveIndex).IsNull();
        await Assert.That(error.InnerException is ArithmeticException).IsTrue();
    }

    private static BoundaryNetworkCurve Line(double z = 0) =>
        BoundaryNetworkCurve.FromPoints([new(255, 0, z), new(0, 0, z)]);

    private static BoundaryNetworkCurve Turn(double height)
    {
        // x(t) = (1-t)(256(1-t)-1), y(t) = height (1-t)^2. The last
        // chord is vertical and exactly height / 65536. For height 1/256
        // the pivot at column 256 is about 3.93e-10 against a 2.94e-8 stop.
        var curve = new BSplineCurve(2,
            [new(255, height, 10), new(-.5, 0, 10), new(0, 0, 10)], [0, 0, 0, 1, 1, 1]);
        return BoundaryNetworkCurve.FromChain([new(curve, new(0, 1))]);
    }
}
