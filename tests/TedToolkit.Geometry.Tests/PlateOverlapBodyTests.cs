namespace TedToolkit.Geometry.Tests;

internal sealed class PlateOverlapBodyTests
{
    private const double Tolerance = .001;
    private static readonly Plane3d Plane = new(new(0, 0, 6), new(0, 0, 1));

    [Test]
    public async Task Should_retain_the_closed_positive_side_of_the_tab_plate()
    {
        var receiver = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var submerged = BrepPrimitives.CreateBox(default, 120, 6, 60).Translate(new(20, 30, 5.5));
        var overlap = submerged.GetPlateOverlap(receiver, Plane, Tolerance);
        await Assert.That(overlap.Kind).IsEqualTo(PlateOverlapKind.Trimmed);
        await Assert.That(overlap.TabPlate!.IsManifoldSolid).IsTrue();
        await Assert.That(overlap.TabPlate.CheckTopology().Length).IsEqualTo(0);
        await Assert.That(overlap.TabPlate.GetVolume()).IsEqualTo(120 * 6 * 59.5).Within(1e-6);
        await Assert.That(overlap.Contact!.Strip.Outer.GetSignedArea().Value).IsEqualTo(720).Within(1e-7);
        await Assert.That(overlap.Contact.Thickness.Faces!.Value.Thickness).IsEqualTo(6).Within(1e-10);
        await Assert.That(submerged.GetVolume()).IsEqualTo(120 * 6 * 60).Within(1e-6);
    }

    [Test]
    public async Task Should_refuse_a_pass_through_but_allow_a_tab_plate_flush_with_the_far_side()
    {
        var receiver = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var wall = BrepPrimitives.CreateBox(default, 120, 6, 60);
        var through = wall.Translate(new(20, 30, -.3)).GetPlateOverlap(receiver, Plane, Tolerance);
        var flush = wall.Translate(new(20, 30, 0)).GetPlateOverlap(receiver, Plane, Tolerance);
        var alongEdge = wall.Translate(new(160, 30, 5.5)).GetPlateOverlap(receiver, Plane, Tolerance);
        await Assert.That(through.Kind).IsEqualTo(PlateOverlapKind.PassesThrough);
        await Assert.That(through.TabPlate).IsNull();
        await Assert.That(flush.Kind).IsEqualTo(PlateOverlapKind.Trimmed);
        await Assert.That(alongEdge.Kind).IsEqualTo(PlateOverlapKind.NoOverlap);
    }

    [Test]
    public async Task Should_join_the_tab_to_the_trimmed_overlap_and_cut_the_corresponding_slot()
    {
        var receiver = BrepPrimitives.CreateBox(default, 160, 100, 6);
        var wall = BrepPrimitives.CreateBox(default, 120, 6, 60);
        var buried = wall.Translate(new(20, 30, 5.5));
        var specification = new TabSlotSpecification(new TabSlotLayout.FixedCount(1), 20, 10, .1, .1, .5, Overshoot: .2);
        await Assert.That(buried.TryCutTabSlotJoint(receiver, Plane, specification, Tolerance, out var cut)).IsTrue();
        await Assert.That(cut!.Plan.IsTrimmedOverlap).IsTrue();
        await Assert.That(cut.Plan.Stretches.Single().Tabs.Single().CanApply).IsTrue();
        await Assert.That(cut.TabPlate.GetVolume()).IsEqualTo(120 * 6 * 59.5 + 720).Within(.001);
        await Assert.That(cut.ReceivingPlate.GetVolume()).IsEqualTo(96_000 - 125.24 * 6).Within(.001);

        var through = wall.Translate(new(20, 30, -.3));
        await Assert.That(through.TryPlanTabSlotJoint(receiver, Plane, specification, Tolerance, out _)).IsFalse();
    }
}
