// Adapts the graph regressions in solidcore-step/src/assembly/touching.rs.

using TedToolkit.Geometry.Convert.Step;

namespace TedToolkit.Geometry.Tests.StepTests;

internal sealed class StepTouchingLoopTests
{
    [Test]
    public async Task Should_walk_a_touching_hole_between_the_outer_uses()
    {
        await CheckWalk([[1, 2, 3, 4], [7, 3, 8]], 0, 0, [1, 2, 3, 8, 7, 3, 4]);
        await CheckWalk([[7, 3, 8], [20, 21], [1, 2, 3, 4]], 2, 2, [1, 2, 3, 8, 7, 3, 4]);
    }

    [Test]
    public async Task Should_walk_a_chain_and_retain_the_first_inner_loop()
    {
        await CheckWalk([[1, 2, 3], [2, 5, 6], [6, 9]], 0, 0, [1, 2, 5, 6, 9, 6, 2, 3]);
        await CheckWalk([[1, 2, 3], [10, 11], [11, 12]], 0, 1, [10, 11, 12, 11]);
    }

    [Test]
    public async Task Should_leave_ambiguous_components_in_place_and_join_disjoint_safe_contacts()
    {
        await Assert.That(TouchingStepLoops.Plan([[1, 2, 3, 4], [2, 9, 4]], 0, [true, true], SamePlace).Walks).IsEmpty();
        await Assert.That(TouchingStepLoops.Plan([[1, 2, 3], [2, 5, 6], [6, 3]], 0, [true, true, true], SamePlace).Walks).IsEmpty();
        await Assert.That(TouchingStepLoops.Plan([[1, 2, 3], [2, 5], [2, 6]], 0, [true, true, true], SamePlace).Walks).IsEmpty();
        await Assert.That(TouchingStepLoops.Plan([[1, 2, 3], [2, 5], [5, 6]], 0, [true, true, false], SamePlace).Walks).IsEmpty();
        await Assert.That(TouchingStepLoops.Plan([[1, 2, 3], [2, 5]], 0, [true, true], (_, _) => false).Walks).IsEmpty();
        await Assert.That(TouchingStepLoops.Plan([[1, 2, 1, 3], [7, 8]], 0, [true, true], SamePlace).Walks).IsEmpty();
        await CheckWalk([[1, 2, 3, 4], [2, 9, 4], [20, 21], [21, 22]], 0, 2, [20, 21, 22, 21]);
    }

    private static async Task CheckWalk(int?[][] starts, int outer, int retained, int?[] expected)
    {
        var walk = TouchingStepLoops.Plan(starts, outer, Enumerable.Repeat(true, starts.Length).ToArray(), SamePlace).Walks.Single();
        await Assert.That(walk.RetainedLoop).IsEqualTo(retained);
        await Assert.That(walk.Trims.Select(use => starts[use.Loop][use.Trim]).SequenceEqual(expected)).IsTrue();
    }

    private static bool SamePlace(StepLoopPosition first, StepLoopPosition second) => true;
}
