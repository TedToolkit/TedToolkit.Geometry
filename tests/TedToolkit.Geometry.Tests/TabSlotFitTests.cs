namespace TedToolkit.Geometry.Tests;

internal sealed class TabSlotFitTests
{
    private const double Tolerance = 1e-6;
    private const double MinimumLand = .5;

    [Test]
    [Arguments(.5, TabSlotFit.OverHole, .4)]
    [Arguments(.1, TabSlotFit.OverHole, 0)]
    [Arguments(.6 - 1e-4, TabSlotFit.OverHole, .5 - 1e-4)]
    [Arguments(.6 + 1e-4, TabSlotFit.Fits, -1)]
    [Arguments(.7, TabSlotFit.Fits, -1)]
    public async Task Should_classify_the_pinned_web_beside_a_circular_hole(double endDistance, TabSlotFit status, double expectedWeb)
    {
        var face = Rectangle(0, 0, 160, 66) with { Holes = [Circle(80, 33, 10)] };
        var slot = TabSlotPlanner.CreateSlotOutline(new(60 - endDistance, 10), new(30, 36), .1);
        var result = TabSlotPlanner.CheckSlot(slot, face, MinimumLand, Tolerance);
        await Assert.That(result.Fit).IsEqualTo(status);
        if (expectedWeb >= 0)
            await Assert.That(result.Web!.Value).IsEqualTo(expectedWeb).Within(1e-9);
        else
            await Assert.That(result.Web).IsNull();
    }

    [Test]
    public async Task Should_distinguish_an_open_plate_edge_contained_holes_and_undecidable_outlines()
    {
        var face = Rectangle(0, 0, 160, 66);
        var open = TabSlotPlanner.CreateSlotOutline(new(-5, 10), new(30, 36), .1);
        var flush = TabSlotPlanner.CreateSlotOutline(new(5, 10), new(60, 65.9), .1);
        await Assert.That(TabSlotPlanner.CheckSlot(open, face, MinimumLand, Tolerance).Fit).IsEqualTo(TabSlotFit.AtEdge);
        await Assert.That(TabSlotPlanner.CheckSlot(flush, face, MinimumLand, Tolerance).Fit).IsEqualTo(TabSlotFit.AtEdge);

        var insideHole = TabSlotPlanner.CreateSlotOutline(new(78, 4), new(32, 34), .1);
        var bigHole = face with { Holes = [Circle(80, 33, 10)] };
        await Assert.That(TabSlotPlanner.CheckSlot(insideHole, bigHole, MinimumLand, Tolerance))
            .IsEqualTo(new TabSlotFitResult(TabSlotFit.OverHole, 0));
        var holdsHole = TabSlotPlanner.CreateSlotOutline(new(59.5, 10), new(30, 36), .1);
        var smallHole = face with { Holes = [Circle(64.5, 33, 1)] };
        await Assert.That(TabSlotPlanner.CheckSlot(holdsHole, smallHole, MinimumLand, Tolerance))
            .IsEqualTo(new TabSlotFitResult(TabSlotFit.OverHole, 0));

        await Assert.That(TabSlotPlanner.CheckSlot(new(new PlanarProfileLoop([])), face, MinimumLand, Tolerance).Fit)
            .IsEqualTo(TabSlotFit.Undecided);
        await Assert.That(() => TabSlotPlanner.CheckSlot(insideHole, bigHole, Tolerance, Tolerance))
            .Throws<ArgumentOutOfRangeException>();
    }

    [Test]
    public async Task Should_pick_the_first_conflicting_pair_and_allow_the_required_land()
    {
        var first = Rectangle(0, 0, 10, 6);
        var clear = Rectangle(10.5, 0, 20, 6);
        var near = Rectangle(10.4, 0, 20, 6);
        var crossing = Rectangle(5, 3, 8, 9);
        var contained = Rectangle(2, 2, 4, 4);
        await Assert.That(TabSlotPlanner.TryFindCutConflict([first, clear], MinimumLand, Tolerance, out var apart)).IsTrue();
        await Assert.That(apart).IsNull();
        await Assert.That(TabSlotPlanner.TryFindCutConflict([first, near], MinimumLand, Tolerance, out var gap)).IsTrue();
        await Assert.That(gap!.Value).IsEqualTo((0, 1));
        await Assert.That(TabSlotPlanner.TryFindCutConflict([clear, first, crossing], MinimumLand, Tolerance, out var crossed)).IsTrue();
        await Assert.That(crossed!.Value).IsEqualTo((1, 2));
        await Assert.That(TabSlotPlanner.TryFindCutConflict([contained, first], MinimumLand, Tolerance, out var enclosed)).IsTrue();
        await Assert.That(enclosed!.Value).IsEqualTo((0, 1));
    }

    [Test]
    public async Task Should_measure_stationary_distances_between_circular_boundaries()
    {
        var reference = Circle(0, 0, 2);
        var separated = Circle(0, 7, 3);
        var concentric = Circle(0, 0, 4);
        var crossing = Circle(0, 3, 3);
        await Assert.That(reference.GetNearestBoundaryDistance(separated, Tolerance)!.Value).IsEqualTo(2).Within(1e-12);
        await Assert.That(reference.GetNearestBoundaryDistance(concentric, Tolerance)!.Value).IsEqualTo(2).Within(1e-12);
        await Assert.That(reference.GetNearestBoundaryDistance(crossing, Tolerance)!.Value).IsEqualTo(0);
    }

    private static PlanarProfileRegion Rectangle(double minX, double minY, double maxX, double maxY) =>
        TabSlotPlanner.CreateSlotOutline(new(minX, maxX - minX), new(minY, maxY), 0);

    private static PlanarProfileLoop Circle(double x, double y, double radius) =>
        new([new ProfileArc(new(x, y), radius, 0, -Math.Tau)]);
}
