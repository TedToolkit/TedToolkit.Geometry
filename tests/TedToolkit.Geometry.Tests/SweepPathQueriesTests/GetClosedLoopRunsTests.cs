namespace TedToolkit.Geometry.Tests.SweepPathQueriesTests;

internal sealed class GetClosedLoopRunsTests
{
    /// <summary>Preserves the source ranges for two closed profiles and returns the whole input when a tail stays open.</summary>
    [Test]
    public async Task Should_partition_complete_loops_and_keep_an_open_remainder_with_the_prefix()
    {
        // solidcore/src/curve/path.rs::tests::a_profile_splits_into_the_loops_it_closes
        var outer = Square(0, 4);
        ICurve3d[] nested = [.. outer, .. Square(1, 1)];
        ICurve3d[] open = [.. outer, new LineSegment3d(new(10, 0, 0), new(11, 0, 0))];

        await Assert.That(SweepPathQueries.GetClosedLoopRuns(nested).SequenceEqual(new Range[] { 0..4, 4..8 })).IsTrue();
        await Assert.That(SweepPathQueries.GetClosedLoopRuns(open).Single()).IsEqualTo(0..5);
        await Assert.That(SweepPathQueries.GetClosedLoopRuns([]).Single()).IsEqualTo(0..0);
        await Assert.That(SweepPathQueries.EndsMeet(outer)).IsTrue();
        await Assert.That(SweepPathQueries.EndsMeet(nested)).IsFalse();
        await Assert.That(SweepPathQueries.EndsMeet(open)).IsFalse();
        await Assert.That(SweepPathQueries.EndsMeet([])).IsFalse();
    }

    /// <summary>Closes the first run exactly at the measured terminal distance.</summary>
    [Test]
    public async Task Should_use_an_inclusive_distance_when_a_second_closed_loop_follows()
    {
        const double separation = 1e-7;
        var near = Square(0, 4);
        near[^1] = new LineSegment3d(new(0, 4, 0), new(0, separation, 0));
        ICurve3d[] nested = [.. near, .. Square(1, 1)];
        var below = double.BitDecrement(separation);

        await Assert.That(SweepPathQueries.EndsMeet(near, separation)).IsTrue();
        await Assert.That(SweepPathQueries.EndsMeet(near, below)).IsFalse();
        await Assert.That(SweepPathQueries.GetClosedLoopRuns(nested, separation).SequenceEqual(new Range[] { 0..4, 4..8 })).IsTrue();
        await Assert.That(SweepPathQueries.GetClosedLoopRuns(nested, below).Single()).IsEqualTo(0..8);
    }

    /// <summary>Distinguishes a terminal match from a certified joined loop.</summary>
    [Test]
    public async Task Should_use_authored_curve_domains_without_treating_terminal_closure_as_a_join_proof()
    {
        var first = new BSplineCurve(1, [new(2, 0, 0), new(3, 0, 0)], [-9, -9, -2, -2]);
        var last = new LineSegment3d(new(6, 0, 0), new(2, 0, 0));
        ICurve3d[] broken = [first, last];

        await Assert.That(SweepPathQueries.EndsMeet(broken, 0)).IsTrue();
        await Assert.That(SweepPathQueries.GetClosedLoopRuns(broken, 0).Single()).IsEqualTo(0..2);
        await Assert.That(SweepPathQueries.CompareClosedLoop(broken)).IsEqualTo(ToleranceVerdict.No);
    }

    private static ICurve3d[] Square(double x, double size)
    {
        Point3d a = new(x, 0, 0);
        Point3d b = new(x + size, 0, 0);
        Point3d c = new(x + size, size, 0);
        Point3d d = new(x, size, 0);
        return [new LineSegment3d(a, b), new LineSegment3d(b, c), new LineSegment3d(c, d), new LineSegment3d(d, a)];
    }
}
