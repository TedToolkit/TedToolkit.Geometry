namespace TedToolkit.Geometry.Tests.PlanarChannelFillTests;

internal sealed partial class TryCreateTests
{
    private const int BudgetFixtureSteps = 10_000;
    private const double BudgetFixtureCut = .0003;

    /// <summary>Budgets the clipped outline while retaining the complete authored channel depth.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_fill_a_short_section_of_walls_that_exceed_the_complete_profile_budget(bool convex)
    {
        var left = BuildBudgetFixtureWall(-3, BudgetFixtureSteps);
        var right = BuildBudgetFixtureWall(3, BudgetFixtureSteps);
        var near = convex ? PlanarChannelClosure.Convex(1) : PlanarChannelClosure.Flat;
        var options = new PlanarChannelFillOptions(Near: near, Far: PlanarChannelClosure.Convex(10), Depth: BudgetFixtureCut);

        var success = PlanarChannelFill.TryCreate(left, right, options, out var fill, out var refusal, new Vector2d(0, 1));

        await Assert.That(success).IsTrue();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.None);
        await Assert.That(fill!.ChannelDepth).IsEqualTo(6);
        await Assert.That(fill.FilledDepth).IsEqualTo(BudgetFixtureCut);
        await Assert.That(fill.IsThrough).IsTrue();
        await Assert.That(fill.ExceededDepthLimit).IsNull();
        var outline = fill.Region.Outer;
        await Assert.That(outline.IsClosed(1e-10)).IsTrue();
        await Assert.That(fill.Region.Holes.IsEmpty).IsTrue();
        await Assert.That(outline.Segments.Length).IsEqualTo(4);
        await Assert.That(outline.Segments.OfType<ProfileArc>().Count()).IsEqualTo(convex ? 1 : 0);
        await Assert.That(outline.Segments[1]).IsEqualTo(new ProfileLine(new(-3, -BudgetFixtureCut), new(3, -BudgetFixtureCut)));
        var expectedArea = 6 * BudgetFixtureCut + (convex ? 25 * Math.Acos(.8) - 12 : 0);
        await Assert.That(outline.GetSignedArea().Value).IsEqualTo(expectedArea).Within(1e-10);
    }

    /// <summary>Refuses the fixed oversized outline when no cut removes its authored wall segments.</summary>
    [Test]
    [Arguments(false)]
    [Arguments(true)]
    public async Task Should_reject_a_complete_outline_past_the_profile_budget(bool depthAtOpening)
    {
        var left = BuildBudgetFixtureWall(-3, BudgetFixtureSteps);
        var right = BuildBudgetFixtureWall(3, BudgetFixtureSteps);
        var options = new PlanarChannelFillOptions(Depth: depthAtOpening ? 6d : null);

        await Assert.That(() => PlanarChannelFill.TryCreate(left, right, options, out _, out _, new Vector2d(0, 1)))
            .Throws<ArgumentException>().WithMessageMatching("*profile segment limit*");
    }

    /// <summary>Checks a disconnected wall segment after the cut level before returning a partial section.</summary>
    [Test]
    public async Task Should_reject_a_disconnected_declared_tail_beyond_the_requested_cut()
    {
        var left = BuildBudgetFixtureWall(-3, BudgetFixtureSteps);
        var right = BuildBudgetFixtureWall(3, BudgetFixtureSteps);
        right[^1] = new ProfileLine(new(4, right[^1].Start.Y), right[^1].End);
        var options = new PlanarChannelFillOptions(Depth: BudgetFixtureCut);

        await Assert.That(() => PlanarChannelFill.TryCreate(left, right, options, out _, out _, new Vector2d(0, 1)))
            .Throws<ArgumentException>().WithMessageMatching("*Consecutive segments of a channel wall must join*");
    }

    /// <summary>Rejects a cut that reaches only one wall before charging that wall's oversized prefix.</summary>
    [Test]
    public async Task Should_refuse_a_one_wall_cut_before_charging_its_oversized_prefix()
    {
        var left = new PlanarProfileSegment[BudgetFixtureSteps + 1];
        for (var i = 0; i < BudgetFixtureSteps; i++)
            left[i] = new ProfileLine(OnExcursion(i), OnExcursion(i + 1));
        left[^1] = new ProfileLine(OnExcursion(BudgetFixtureSteps), new(0, -1));
        PlanarProfileSegment[] right = [new ProfileLine(new(3, 0), new(0, -1))];
        var options = new PlanarChannelFillOptions(Depth: 3.8);

        var success = PlanarChannelFill.TryCreate(left, right, options, out var fill, out var refusal, new Vector2d(0, 1));

        await Assert.That(success).IsFalse();
        await Assert.That(fill).IsNull();
        await Assert.That(refusal.Failure).IsEqualTo(PlanarChannelFillFailure.InvalidSection);

        static Point2d OnExcursion(int i) => new(-3d - (double)i / BudgetFixtureSteps, -4d * i / BudgetFixtureSteps);
    }

    /// <summary>Includes all five requested blend pieces in the budget before offering a contour-height fit.</summary>
    [Test]
    public async Task Should_budget_the_blend_closure_before_offering_a_height_retry()
    {
        var steps = PlanarProfileTopology.MaximumProfileSegments / 2 - 1;
        var left = BuildBudgetFixtureWall(-3, steps);
        var right = BuildBudgetFixtureWall(3, steps);
        var options = new PlanarChannelFillOptions(Near: PlanarChannelClosure.ConvexBlended(5, 1));

        await Assert.That(() => PlanarChannelFill.TryCreate(left, right, options, out _, out _, new Vector2d(0, 1)))
            .Throws<ArgumentException>().WithMessageMatching("*profile segment limit*");
    }

    private static PlanarProfileSegment[] BuildBudgetFixtureWall(double x, int steps)
    {
        var wall = new PlanarProfileSegment[steps];
        for (var i = 0; i < wall.Length; i++)
            wall[i] = new ProfileLine(new(x, -6d * i / steps), new(x, -6d * (i + 1) / steps));
        return wall;
    }
}
