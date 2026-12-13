namespace TedToolkit.Geometry.Tests;

internal sealed class PlanarChannelBridgeTests
{
    [Test]
    [Arguments(1d)]
    [Arguments(-1d)]
    public async Task Should_bridge_two_touching_rounds_from_the_requested_side(double sign)
    {
        await Assert.That(PlanarChannelBridge.TryCreate(Round(-5, 0, 5), Round(5, 0, 5), new(0, sign), 0,
            out var result, out var refusal)).IsTrue();
        var bridge = result!;
        await AssertPoint(bridge.LeftToe, new(-5, sign * 5));
        await AssertPoint(bridge.RightToe, new(5, sign * 5));
        await AssertPoint(bridge.LeftWall!.End, default);
        await AssertPoint(bridge.RightWall!.End, default);
        await Assert.That(bridge.Normal.Y).IsEqualTo(sign).Within(1e-12);
        await Assert.That(bridge.Depth).IsEqualTo(5).Within(1e-10);
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelBridgeFailure.None);

        var outline = new PlanarProfileLoop([bridge.LeftWall!, bridge.RightWall!.Reverse(), new ProfileLine(bridge.RightToe, bridge.LeftToe)]);
        await Assert.That(outline.IsClosed(1e-9)).IsTrue();
        await Assert.That(Math.Abs(outline.GetSignedArea().Value)).IsEqualTo(50 - 12.5 * Math.PI).Within(1e-7);
    }

    [Test]
    public async Task Should_keep_the_separate_roots_of_rounds_with_different_radii()
    {
        Point2d left = new(-6, 0);
        Point2d right = new(4, -2);
        var between = right.OffsetFrom(left);
        var axis = between * (1 / between.Length);
        await Assert.That(PlanarChannelBridge.TryCreate(Round(left.X, left.Y, 6), Round(right.X, right.Y, 4), new(0, 1), 0,
            out var result, out _)).IsTrue();
        var bridge = result!;

        await Assert.That(bridge.Normal.X).IsGreaterThan(0);
        await Assert.That(bridge.Normal.Y).IsGreaterThan(0);
        await Assert.That(bridge.Normal.Length).IsEqualTo(1).Within(1e-12);
        await AssertPoint(bridge.LeftToe, left.Along(bridge.Normal, 6));
        await AssertPoint(bridge.RightToe, right.Along(bridge.Normal, 4));
        await Assert.That(bridge.RightToe.OffsetFrom(bridge.LeftToe).Dot(bridge.Normal)).IsEqualTo(0).Within(1e-9);
        await AssertPoint(bridge.LeftWall!.End, left.Along(axis, 6));
        await AssertPoint(bridge.RightWall!.End, right.Along(axis, -4));
    }

    [Test]
    [Arguments(6d, false)]
    [Arguments(3d, false)]
    [Arguments(3d, true)]
    public async Task Should_end_a_line_and_round_at_the_crossing_nearest_the_bridge(double center, bool reverse)
    {
        var corner = new ProfileLine(new(0, 6), new(0, -8));
        var rod = Round(center, 0, 6);
        var root = new Point2d(0, Math.Sqrt(36 - center * center));
        await Assert.That(PlanarChannelBridge.TryCreate(reverse ? rod : corner, reverse ? corner : rod, new(0, 1), 0,
            out var result, out _)).IsTrue();
        var bridge = result!;

        await AssertPoint(bridge.LeftToe, new(reverse ? center : 0, 6));
        await AssertPoint(bridge.RightToe, new(reverse ? 0 : center, 6));
        await AssertPoint(bridge.LeftWall!.End, root);
        await AssertPoint(bridge.RightWall!.End, root);
        await Assert.That(bridge.Depth).IsEqualTo(6 - root.Y).Within(1e-9);
    }

    /// <summary>Reports the requested depth and the admissible retry for the native bridge refusal.</summary>
    [Test]
    public async Task Should_cut_at_a_lowered_line_and_report_an_admissible_depth_for_a_refusal()
    {
        const double tolerance = 1e-6;
        var a = Round(-5, 0, 5);
        var b = Round(5, 0, 5);
        await Assert.That(PlanarChannelBridge.TryCreate(a, b, new(0, 1), 1, out var result, out _, tolerance)).IsTrue();
        var bridge = result!;
        await AssertPoint(bridge.LeftToe, new(-2, 4));
        await AssertPoint(bridge.RightToe, new(2, 4));
        await Assert.That(PlanarChannelBridge.TryCreate(a, b, new(0, 1), 5, out _, out var refusal, tolerance)).IsFalse();
        var (failure, maximumBelow) = refusal;
        await Assert.That(failure).IsEqualTo(PlanarChannelBridgeFailure.FaceBelowRoot);
        await Assert.That(refusal.RequestedBelow ?? double.NaN).IsEqualTo(5d);
        await Assert.That(maximumBelow ?? double.NaN).IsEqualTo(5 - 2 * tolerance).Within(1e-12);
        var legacyValue = new PlanarChannelBridgeRefusal(failure, maximumBelow);
        await Assert.That(legacyValue.RequestedBelow).IsNull();
        await Assert.That(PlanarChannelBridge.TryCreate(a, b, new(0, 1), maximumBelow!.Value,
            out _, out var retriedRefusal, tolerance)).IsTrue();
        await Assert.That(retriedRefusal.RequestedBelow).IsNull();
    }

    /// <summary>Refuses when no line touches both walls and reports no requested-depth payload.</summary>
    [Test]
    public async Task Should_refuse_an_inaccessible_root_or_invalid_wall_pair()
    {
        var a = new ProfileArc(new(-5, 0), 5, Math.PI / 2, Math.PI / 2);
        var b = Round(5, 0, 5);
        await Assert.That(PlanarChannelBridge.TryCreate(a, b, new(0, 1), 0, out _, out var refusal)).IsFalse();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelBridgeFailure.NoTouchingLine);
        await Assert.That(refusal.RequestedBelow).IsNull();
        await Assert.That(() => PlanarChannelBridge.TryCreate(Round(-4, 0, 5), b, new(0, 1), 0, out _, out _))
            .Throws<ArgumentException>();
        await Assert.That(() => PlanarChannelBridge.TryCreate(a, b, new(double.PositiveInfinity, 1), 0, out _, out _))
            .Throws<ArgumentException>();
        await Assert.That(() => PlanarChannelBridge.TryCreate(new ProfileLine(new(-1, 5), new(-1, 0)),
            new ProfileLine(new(1, 5), new(1, 0)), new(0, 1), 0, out _, out _)).Throws<ArgumentException>();
    }

    private static ProfileArc Round(double x, double y, double radius) => new(new(x, y), radius, 0, Math.Tau);

    private static async Task AssertPoint(Point2d actual, Point2d expected) =>
        await Assert.That(actual.DistanceTo(expected)).IsLessThanOrEqualTo(1e-9);
}
