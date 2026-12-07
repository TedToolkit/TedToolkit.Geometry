namespace TedToolkit.Geometry.Tests;

internal sealed class TabSlotJointGroupTests
{
    private const double Tolerance = .001;
    private static readonly Plane3d Top = new(new(0, 0, 6), new(0, 0, 1));
    private static readonly Plane3d Bottom = new(default, new(0, 0, -1));
    private static readonly Plane3d Side = new(new(160, 0, 0), new(1, 0, 0));
    private static readonly TabSlotSpecification Specification =
        new(new TabSlotLayout.FixedCount(2), 10, 5, .1, .1, .5, Protrusion: 1, Overshoot: .5);

    [Test]
    public async Task Should_keep_the_first_joint_when_slots_collide_and_count_only_accepted_tools()
    {
        Brep[] plates = [Shelf(), Wall(30), Wall(60),
            BrepPrimitives.CreateBox(default, 6, 80, 60).Translate(new(27, 20, 6)),
            Wall(30).Translate(new(180, 0, 0))];
        var result = TabSlotPlanner.PlanJoints(plates,
            [Joint(1, Top), Joint(3, Top), Joint(2, Top), Joint(4, Top)], Tolerance);

        await Assert.That(result.Joints.Select(joint => joint.Status).SequenceEqual(
            [TabSlotJointGroupStatus.Planned, TabSlotJointGroupStatus.MeetsOtherJoint,
                TabSlotJointGroupStatus.Planned, TabSlotJointGroupStatus.PairRefused])).IsTrue();
        await Assert.That(result.Joints[1].EarlierJoint).IsEqualTo(0);
        await Assert.That(result.FacesPerPlate.SequenceEqual([24L, 12L, 12L, 0L, 0L])).IsTrue();

        var reversed = TabSlotPlanner.PlanJoints(plates, [Joint(3, Top), Joint(1, Top)], Tolerance);
        await Assert.That(reversed.Joints[0].Status).IsEqualTo(TabSlotJointGroupStatus.Planned);
        await Assert.That(reversed.Joints[1].Status).IsEqualTo(TabSlotJointGroupStatus.MeetsOtherJoint);
        await Assert.That(reversed.Joints[1].EarlierJoint).IsEqualTo(0);
    }

    [Test]
    public async Task Should_compare_slots_cut_from_both_sides_of_the_same_shelf()
    {
        Brep[] plates = [Shelf(), Wall(30), Wall(30, -60), Wall(60, -60)];
        var result = TabSlotPlanner.PlanJoints(plates,
            [Joint(1, Top), Joint(2, Bottom), Joint(3, Bottom)], Tolerance);

        await Assert.That(result.Joints[0].Status).IsEqualTo(TabSlotJointGroupStatus.Planned);
        await Assert.That(result.Joints[1].Status).IsEqualTo(TabSlotJointGroupStatus.MeetsOtherJoint);
        await Assert.That(result.Joints[1].EarlierJoint).IsEqualTo(0);
        await Assert.That(result.Joints[2].Status).IsEqualTo(TabSlotJointGroupStatus.Planned);
        await Assert.That(result.FacesPerPlate.SequenceEqual([24L, 12L, 0L, 12L])).IsTrue();
    }

    [Test]
    public async Task Should_assign_axes_only_to_joints_with_at_least_one_accepted_slot()
    {
        var post = BrepPrimitives.CreateBox(default, 40, 60, 4).Translate(new(160, 20, 1));
        Brep[] plates = [Shelf(), Wall(94), post, Wall(30)];

        var refusedSlots = TabSlotPlanner.PlanJoints(plates, [Joint(1, Top), Joint(2, Side)], Tolerance);
        await Assert.That(refusedSlots.Joints[0].Status).IsEqualTo(TabSlotJointGroupStatus.Planned);
        await Assert.That(refusedSlots.FacesPerPlate[1]).IsEqualTo(0);
        await Assert.That(refusedSlots.Joints[1].Status).IsEqualTo(TabSlotJointGroupStatus.Planned);
        await Assert.That(refusedSlots.FacesPerPlate[2]).IsEqualTo(12);

        var conflictingDirection = TabSlotPlanner.PlanJoints(plates, [Joint(3, Top), Joint(2, Side)], Tolerance);
        await Assert.That(conflictingDirection.Joints[1].Status).IsEqualTo(TabSlotJointGroupStatus.OtherDirection);
        await Assert.That(conflictingDirection.Joints[1].EarlierJoint).IsEqualTo(0);
        await Assert.That(conflictingDirection.FacesPerPlate[2]).IsEqualTo(0);
    }

    [Test]
    public async Task Should_report_the_largest_tool_face_budget_with_exact_thresholds()
    {
        await Assert.That(TabSlotPlanner.CheckToolFaceBudget([])).IsNull();
        await Assert.That(TabSlotPlanner.CheckToolFaceBudget([800])).IsNull();
        await Assert.That(TabSlotPlanner.CheckToolFaceBudget([800, 2_000])).IsEqualTo(new TabSlotToolFaceBudget(1, 2_000, false));
        await Assert.That(TabSlotPlanner.CheckToolFaceBudget([800, 2_001, 2_001])).IsEqualTo(new TabSlotToolFaceBudget(1, 2_001, true));
    }

    private static Brep Shelf() => BrepPrimitives.CreateBox(default, 160, 100, 6);

    private static Brep Wall(double y, double z = 6) =>
        BrepPrimitives.CreateBox(default, 120, 6, 60).Translate(new(20, y, z));

    private static TabSlotJointRequest Joint(int tab, Plane3d plane) => new(tab, 0, plane, Specification);
}
