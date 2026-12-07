using TedToolkit.Geometry.Convert;
using TedToolkit.Geometry.Ops;

namespace TedToolkit.Geometry.Tests;

internal sealed class TabSlotJointBodyTests
{
    private const double Tolerance = .001;
    private static readonly Plane3d Plane = new(new(0, 0, 6), new(0, 0, 1));

    [Test]
    public async Task Should_join_three_tabs_and_cut_their_slots_in_the_pinned_pair_of_plates()
    {
        var wall = BrepPrimitives.CreateBox(default, 120, 6, 60).Translate(new(20, 30, 6));
        var receiver = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var specification = new TabSlotSpecification(new TabSlotLayout.FixedCount(3), 20, 10, .1, .1, .5, Overshoot: .2);
        await Assert.That(BrepOperations.TryCutTabSlotJoint(BrepConverter.ToRecord(wall), BrepConverter.ToRecord(receiver),
            Plane, specification, Tolerance, out var result)).IsTrue();
        var cut = result!;
        await Assert.That(cut.Plan.Run).IsEqualTo(new Vector2d(1, 0));
        var planned = cut.Plan.Stretches.Single().Tabs;
        await Assert.That(planned.Length).IsEqualTo(3);
        await Assert.That(planned.Select(tab => tab.Placement.Start).ToArray()).IsEquivalentTo(new[] { 30d, 70d, 110d });
        await Assert.That(planned.All(tab => tab.CanApply)).IsTrue();
        var joined = BrepConverter.ToKernel(cut.TabPlate);
        var slotted = BrepConverter.ToKernel(cut.ReceivingPlate);
        await Assert.That(joined.IsManifoldSolid && slotted.IsManifoldSolid).IsTrue();
        await Assert.That(joined.GetVolume()).IsEqualTo(43_200 + 3 * 720).Within(.001);
        await Assert.That(slotted.GetVolume()).IsEqualTo(96_000 - 3 * 125.24 * 6).Within(.001);
        await Assert.That(wall.GetVolume()).IsEqualTo(43_200).Within(.001);
        await Assert.That(receiver.GetVolume()).IsEqualTo(96_000).Within(.001);
    }

    [Test]
    public async Task Should_keep_the_rejection_reason_when_a_slot_opens_at_the_receiving_edge()
    {
        var wall = BrepPrimitives.CreateBox(default, 120, 6, 60).Translate(new(-10, 30, 6));
        var receiver = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var specification = new TabSlotSpecification(new TabSlotLayout.FixedCount(2), 20, 0, .1, .1, .5);
        await Assert.That(wall.TryPlanTabSlotJoint(receiver, Plane, specification, Tolerance, out var plan)).IsTrue();
        var tabs = plan!.Stretches.Single().Tabs;
        await Assert.That(tabs[0].Placement.Start).IsEqualTo(-10).Within(1e-9);
        await Assert.That(tabs[0].SlotFit.Fit).IsEqualTo(TabSlotFit.AtEdge);
        await Assert.That(tabs[0].CanApply).IsFalse();
        await Assert.That(tabs[1].CanApply).IsTrue();
    }
}
