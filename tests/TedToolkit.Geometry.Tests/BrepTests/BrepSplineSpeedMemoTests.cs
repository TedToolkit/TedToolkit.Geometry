namespace TedToolkit.Geometry.Tests;

internal sealed class BrepSplineSpeedMemoTests
{
    [Test]
    public async Task Should_preserve_the_speed_witness_on_repeated_edge_validation()
    {
        // This cubic represents x = 3(t - 1/4)^2 on [0, 1].
        var curve = Turn();
        var uncached = curve.FindFirstLowSpeed();
        var interval = new ParameterInterval(0, 1);
        var wire = new Brep([new(curve.Evaluate(interval.Min)), new(curve.Evaluate(interval.Max))],
            [new(curve, interval, new(0), new(1))], [], [], [new(new(0), [], [new(0)])], [new(true, [new(0)])]);

        var first = wire.CheckEdgeGeometry(new(0));
        var again = wire.CheckEdgeGeometry(new(0));

        await Assert.That(first.LowSpeedIssue.HasValue).IsTrue();
        var witness = first.LowSpeedIssue!.Value;
        await Assert.That(witness.Minimum.Parameters.Min).IsEqualTo(.25).Within(1e-9);
        await Assert.That(witness.Minimum.Speed).IsEqualTo(0d).Within(1e-9);
        await Assert.That(first.LowSpeedIssue).IsEqualTo(uncached);
        await Assert.That(again.LowSpeedIssue).IsEqualTo(first.LowSpeedIssue);
        await Assert.That(again.Issues).IsEqualTo(first.Issues);
        await Assert.That(() => wire.CheckEdgeGeometry(new(0), cancellationToken: new(true))).Throws<OperationCanceledException>();
    }

    [Test]
    public async Task Should_keep_exact_content_and_completed_no_issue_results()
    {
        var memo = new Brep.ValidationSplineSpeedMemo();
        var initial = memo.FindFirstLowSpeed(Turn(), default);
        var equalCurveHit = memo.TryGet(Turn(), out var restored);

        await Assert.That(initial.HasValue).IsTrue();
        await Assert.That(equalCurveHit).IsTrue();
        await Assert.That(restored).IsEqualTo(initial);
        await Assert.That(memo.TryGet(Turn(firstY: BitConverter.Int64BitsToDouble(long.MinValue)), out _)).IsFalse();
        await Assert.That(memo.TryGet(Turn(end: 2), out _)).IsFalse();
        await Assert.That(memo.TryGet(Turn(weights: [1, 1, 1, 1]), out _)).IsFalse();
        await Assert.That(() => memo.FindFirstLowSpeed(Turn(), new(true))).Throws<OperationCanceledException>();

        var regular = Straight(0);
        await Assert.That(memo.FindFirstLowSpeed(regular, default)).IsNull();
        var noIssueHit = memo.TryGet(Straight(0), out var noIssue);
        await Assert.That(noIssueHit).IsTrue();
        await Assert.That(noIssue).IsNull();
    }

    [Test]
    public async Task Should_evict_by_insertion_order_and_leave_failed_searches_uncached()
    {
        var memo = new Brep.ValidationSplineSpeedMemo();
        var impossible = new BSplineCurve(3, [new(-1e308, 0, 0), new(-1, 0, 0), new(1, 0, 0), new(1e308, 0, 0)],
            [0, 0, 0, 0, 1, 1, 1, 1]);
        await Assert.That(() => memo.FindFirstLowSpeed(impossible, default)).Throws<ArithmeticException>();
        await Assert.That(memo.TryGet(impossible, out _)).IsFalse();
        await Assert.That(() => memo.FindFirstLowSpeed(Straight(-1), new(true))).Throws<OperationCanceledException>();
        await Assert.That(memo.TryGet(Straight(-1), out _)).IsFalse();

        for (var i = 0; i < Brep.ValidationSplineSpeedMemo.Capacity; i++)
            memo.FindFirstLowSpeed(Straight(i), default);
        await Assert.That(memo.TryGet(Straight(0), out _)).IsTrue();
        memo.FindFirstLowSpeed(Straight(Brep.ValidationSplineSpeedMemo.Capacity), default);

        await Assert.That(memo.TryGet(Straight(0), out _)).IsFalse();
        await Assert.That(memo.TryGet(Straight(1), out _)).IsTrue();
        await Assert.That(memo.TryGet(Straight(Brep.ValidationSplineSpeedMemo.Capacity), out _)).IsTrue();
    }

    private static BSplineCurve Turn(double firstY = 0, double end = 1, ReadOnlySpan<double> weights = default) =>
        new(3, [new(.1875, firstY, 0), new(-.3125, 0, 0), new(.1875, 0, 0), new(1.6875, 0, 0)],
            [0, 0, 0, 0, end, end, end, end], weights);

    private static BSplineCurve Straight(double x) => new(3, [new(x, 0, 0), new(x + 1, 0, 0), new(x + 2, 0, 0), new(x + 3, 0, 0)],
        [0, 0, 0, 0, 1, 1, 1, 1]);
}
